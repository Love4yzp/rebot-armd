//! Metered STS3215 executor adapter. The line owns TX admission and all RX attribution.

use std::time::{Duration, Instant};

use crate::driver::ext::RequestedDisableContext;
use crate::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds,
    StopOutput, TorqueEvidence, TorqueReg,
};
use crate::driver::*;
use crate::model::JointState;
use crate::protocol::feetech;
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::{BoundedIoError, Transport};

use super::disable_key::{BeginKeyDecision, PollKeyDecision, RequestedDisableKeyState};
use super::line_types::{FenceSources, RxSinkBuf, Tx, TxClass, TxFence, TxRefusal};
use super::torque_sequence::TorqueSequence;

const MAX_TX: u16 = 3;
const MAX_RX: u16 = 64;
const UNIT: Duration = Duration::from_micros(3500);
const STALL: Duration = Duration::from_millis(100);
const TORQUE_POLL: Duration = Duration::from_millis(40);
const TORQUE_FRESH: Duration = Duration::from_millis(100);
const FIRST_PROOF_WINDOW: Duration = Duration::from_millis(40);
const TORQUE_WINDOW: Duration = Duration::from_millis(500);

#[derive(Clone, Copy)]
enum Phase {
    Preseed,
    Actuate,
    Verify,
}

#[derive(Clone, Copy)]
struct Transition {
    disable: Option<DisableKind>,
    phase: Phase,
    expires: Instant,
    fence: TxFence,
    park: Option<(Option<u64>, Option<u64>)>,
    mask: u64,
    retry_after: Option<Instant>,
    requested_ctx: Option<RequestedDisableContext>,
}

impl Transition {
    fn target(self) -> TorqueReg {
        if self.disable.is_some() {
            TorqueReg::Off
        } else {
            TorqueReg::On
        }
    }

    fn protective(self) -> bool {
        matches!(self.disable, Some(DisableKind::DisableProtective { .. }))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PositionAuthority {
    Unverified,
    Ready,
    AwaitingReadback { deadline: Instant },
}

pub(in crate::driver::bus_servo) struct FeetechRt {
    position_authority: [PositionAuthority; MAX_DOF],
    torque_status: [u8; MAX_DOF],
    pub(in crate::driver::bus_servo) active: bool,
    sequence: TorqueSequence,
    read_active: bool,
    next_torque_poll: Option<Instant>,
    relock_written: Option<usize>,
    pose_owed: bool,
    pub(in crate::driver::bus_servo) enable_dispatched: bool,
    transition: Option<Transition>,
    finished: Option<TorqueOutcome>,
    release_stamp: (u64, u64),
    enable_authority: (Option<Instant>, Option<u64>),
    disable_authority: (Option<Instant>, Option<u64>),
    disable_keys: RequestedDisableKeyState,
    output_lease: Option<u64>,
    target_sent: u64,
    last_goal_steps: [Option<u16>; MAX_DOF],
    motion_wait_since: Option<Instant>,
    hold_wait_since: Option<Instant>,
}

impl FeetechRt {
    pub(in crate::driver::bus_servo) fn new() -> Self {
        Self {
            position_authority: [PositionAuthority::Unverified; MAX_DOF],
            torque_status: [0; MAX_DOF],
            active: false,
            sequence: TorqueSequence::new(),
            read_active: false,
            next_torque_poll: None,
            relock_written: None,
            pose_owed: true,
            enable_dispatched: false,
            transition: None,
            finished: None,
            release_stamp: (0, 0),
            enable_authority: (None, None),
            disable_authority: (None, None),
            disable_keys: RequestedDisableKeyState::new(),
            output_lease: None,
            target_sent: 0,
            last_goal_steps: [None; MAX_DOF],
            motion_wait_since: None,
            hold_wait_since: None,
        }
    }

    pub(in crate::driver::bus_servo) fn pending(&self) -> bool {
        self.transition.is_some()
    }
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(in crate::driver::bus_servo) fn rt_available(&self) -> bool {
        self.line.transport().supports_bounded_io()
            && (1..=MAX_DOF).contains(&self.servo_ids.len())
            && self
                .servo_ids
                .iter()
                .enumerate()
                .all(|(i, id)| *id < feetech::BROADCAST_ID && !self.servo_ids[..i].contains(id))
    }

    pub(in crate::driver::bus_servo) fn rt_set_mode(&mut self, active: bool) {
        if self.rt.active == active {
            self.rt.disable_keys.clear_installed();
            return;
        }
        self.line.finish_exchange(false);
        self.line.set_hold_owed(false);
        self.rt = FeetechRt::new();
        self.rt.active = active;
        if active {
            self.reported_enable.fill(None);
            self.last_enable_confirmed.fill(None);
        }
        self.rt.sequence.reset(self.clock_now());
    }

    fn axis_mask(&self) -> u64 {
        (1_u64 << self.servo_ids.len().min(MAX_DOF)) - 1
    }

    fn rt_submit(
        &mut self,
        class: TxClass,
        bytes: &[u8],
        fence: TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
        deadline: Option<Instant>,
        reply: bool,
    ) -> Tx {
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(),
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            client_park_gens: park,
            current_lease_gen: None,
        };
        self.line
            .tx_rt(class, bytes, &fence, &sources, deadline, reply)
    }

    fn rt_cancel_read(&mut self) {
        if self.rt.read_active {
            self.line.finish_exchange(false);
            self.rt.sequence.abort();
            self.rt.read_active = false;
        }
    }

    pub(in crate::driver::bus_servo) fn rt_abort_enable(&mut self) {
        if self.rt.transition.is_some_and(|job| job.disable.is_none()) {
            self.rt_cancel_read();
            self.rt.transition = None;
            self.rt.finished = None;
        }
    }

    pub(in crate::driver::bus_servo) fn rt_disarmed(&self) -> bool {
        let now = self.clock_now();
        self.rt.transition.is_none()
            && !self.rt.enable_dispatched
            && self.is_feedback_valid()
            && !self.servo_ids.is_empty()
            && (0..self.servo_ids.len())
                .all(|axis| self.rt_torque_verified(axis, TorqueReg::Off, now))
    }

    fn rt_torque_verified(&self, axis: usize, target: TorqueReg, now: Instant) -> bool {
        let evidence = self.rt.sequence.evidence(axis);
        evidence.state == target
            && evidence.reads >= 2
            && evidence.request_seq > evidence.last_torque_tx_seq
            && evidence.at.is_some_and(|at| now < at + TORQUE_FRESH)
    }

    fn rt_intake(&mut self) -> Result<bool, ArmDriverError> {
        self.rt_pump(false)
    }

    fn rt_pump(&mut self, after_output: bool) -> Result<bool, ArmDriverError> {
        let mut frames = RxSinkBuf::new(self.clock_now());
        let gate = self.estop_gate.as_ref();
        let stamp = self.rt.release_stamp;
        let result = if after_output {
            self.line.pump_after_output(&mut frames, &mut || {
                gate.is_none_or(|g| !g.pending() && g.generations() == stamp)
            })
        } else {
            self.line.pump_rt(&mut frames)
        };
        for frame in frames.as_slice().iter().filter(|frame| frame.attributed) {
            if frame.request_register == Some(feetech::REG_TORQUE_ENABLE) {
                if let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) {
                    self.rt.torque_status[axis] = frame.error;
                    self.motor_status[axis] = frame.error;
                    self.rt.sequence.record(
                        axis,
                        &frame.params[..usize::from(frame.params_len)],
                        frame.rx_at,
                    );
                    // Surplus data can invalidate positive evidence, but must
                    // never undo a withdrawal of position authority.
                    let raw = frame.params[0];
                    if raw == 0 {
                        self.rt.position_authority[axis] = PositionAuthority::Unverified;
                    }
                    if raw == 0 && self.reported_enable[axis] == Some(1) {
                        self.reported_torque_loss_sample_seq =
                            self.reported_torque_loss_sample_seq.wrapping_add(1).max(1);
                    }
                    if raw <= 1 && self.reported_enable[axis] == Some(1 - raw) {
                        self.reported_enable[axis] = None;
                        self.last_enable_confirmed[axis] = None;
                    }
                }
            } else if frame.request_register == Some(feetech::REG_LOCK)
                && frame.error == 0
                && frame.params_len == 1
                && frame.params[0] == 1
            {
                if let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) {
                    self.relock_mask &= !(1 << axis);
                    self.rt.relock_written = None;
                }
            } else if frame.request_register == Some(feetech::REG_PRESENT_POSITION)
                && frame.params_len == 8
            {
                let mut params = [0; 8];
                params.copy_from_slice(&frame.params[..8]);
                self.apply_decoded_position_reply(
                    frame.id,
                    frame.error,
                    &params,
                    frame.rx_at,
                    frame.req_started_at,
                );
                // Keep the release's torque-read status available when a pose
                // exchange follows it in the same release.
                if let Some(axis) = self.servo_ids.iter().position(|&id| id == frame.id) {
                    self.motor_status[axis] |= self.rt.torque_status[axis];
                }
            }
        }
        let invalid = result.as_ref().map_or(true, |out| out.saw_surplus);
        let drained = result.as_ref().is_ok_and(|out| out.saw_empty);
        if self.rt.read_active && (invalid || (!self.line.has_exchange() && drained)) {
            let timely = self
                .rt
                .transition
                .is_none_or(|job| self.clock_now() < job.expires);
            if timely && !invalid {
                self.rt.read_active = false;
                self.rt.sequence.finish();
            } else {
                self.rt_cancel_read();
            }
            self.rt_publish_torque();
            if let Some(job) = &mut self.rt.transition {
                job.retry_after = None;
            }
        }
        result.map(|out| out.saw_empty).map_err(serial_io)
    }

    fn rt_publish_torque(&mut self) {
        let now = self.clock_now();
        if self.rt.transition.is_some_and(|job| now >= job.expires) {
            return;
        }
        for axis in 0..self.servo_ids.len() {
            let e = self.rt.sequence.evidence(axis);
            if e.reads == 0 || e.request_seq <= e.last_torque_tx_seq {
                continue;
            }
            let Some(at) = e.at else { continue };
            if e.state == TorqueReg::Off && e.reads >= 2 {
                if self.last_enable_confirmed[axis] != Some(at) {
                    self.record_reported_enable(axis, 0, at);
                }
                continue;
            }
            if e.state != TorqueReg::On {
                continue;
            }
            let authority = &mut self.rt.position_authority[axis];
            let deadline = match *authority {
                PositionAuthority::AwaitingReadback { deadline } => Some(deadline),
                PositionAuthority::Ready => {
                    if self.last_enable_confirmed[axis] == Some(at) {
                        continue;
                    }
                    self.last_enable_confirmed[axis].map(|at| at + TORQUE_FRESH)
                }
                PositionAuthority::Unverified => continue,
            };
            if deadline.is_none_or(|deadline| at >= deadline) || now >= at + TORQUE_FRESH {
                *authority = PositionAuthority::Unverified;
                continue;
            }
            *authority = PositionAuthority::Ready;
            self.record_reported_enable(axis, 1, at);
        }
    }

    pub(in crate::driver::bus_servo) fn rt_start_requested_disable_default(&mut self) -> Result<TorqueProgress, ArmDriverError> {
        let ctx = self.rt.disable_keys.require_installed()?;
        self.rt_start_torque(Some(DisableKind::DisableRequested { started_at: ctx.attempt_started_at }), None)
    }

    pub(in crate::driver::bus_servo) fn rt_start_client_park_default(
        &mut self,
        max_rx_frames: Option<u16>,
        expected_stop_gen: Option<u64>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let ctx = self.rt.disable_keys.require_installed()?;
        let initial_estop_gen = self.estop_gate.as_ref().map(|g| g.generations().0);
        if let Some(max) = max_rx_frames { self.line.tighten_rx(max); }
        self.rt_start_torque(
            Some(DisableKind::DisableRequested { started_at: ctx.attempt_started_at }),
            Some((initial_estop_gen, expected_stop_gen)),
        )
    }

    fn rt_retry_active_requested_disable(
        &mut self,
        disable: Option<DisableKind>,
        park: Option<(Option<u64>, Option<u64>)>,
        ctx: RequestedDisableContext,
        extend_deadline_from: Option<Instant>,
        now: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if let Some(job) = self.rt.transition {
            let new_expires = extend_deadline_from.map_or(job.expires, |s| s + STOPPED_DISABLE_REQUEST_LIFETIME);
            if now >= new_expires { return Err(ArmDriverError::DisableRequestExpired); }
            if matches!(job.phase, Phase::Actuate) && self.evaluate_rest_pose_gate() == RestPoseGateStatus::RefusedNonRest {
                return Err(ArmDriverError::TorqueOffWouldDrop);
            }
            if let Some((e, s)) = park { self.client_park_stop_check(e, s)?; }
            self.rt.transition = Some(Transition { disable, expires: new_expires, requested_ctx: Some(ctx), ..job });
            self.rt.disable_keys.commit_started(ctx);
        }
        self.rt_poll_torque(now + UNIT)
    }

    pub(in crate::driver::bus_servo) fn rt_start_torque(
        &mut self,
        disable: Option<DisableKind>,
        park: Option<(Option<u64>, Option<u64>)>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !self.rt_available() { return Err(ArmDriverError::ProtocolStatic("FEETECH_RT_LINE_UNAVAILABLE")); }
        let now = self.clock_now();
        let protective = matches!(disable, Some(DisableKind::DisableProtective { .. }));
        if !protective && self.rt.transition.is_some_and(|job| {
            job.protective() || (disable.is_none() && job.disable.is_some() && matches!(job.phase, Phase::Verify))
        }) {
            return Err(ArmDriverError::ProtocolStatic("FEETECH_DISABLE_PENDING"));
        }
        let requested_ctx = if let Some(DisableKind::DisableRequested { started_at }) = disable {
            let active_requested = self.rt.transition.and_then(|job| job.requested_ctx);
            match self.rt.disable_keys.evaluate_begin(started_at, park, self.rt.disable_authority.1, active_requested)? {
                BeginKeyDecision::KeepActive => return self.rt_poll_torque(now + UNIT),
                BeginKeyDecision::RetryActive { ctx, extend_deadline_from } => {
                    return self.rt_retry_active_requested_disable(disable, park, ctx, extend_deadline_from, now);
                }
                BeginKeyDecision::Terminal(outcome) => return Ok(TorqueProgress::Done(outcome)),
                BeginKeyDecision::StartNew(ctx) => Some(ctx),
            }
        } else {
            if self.rt.transition.is_some_and(|job| job.park == park && job.disable == disable) {
                return self.rt_poll_torque(now + UNIT);
            }
            None
        };
        let mut expires = now + TORQUE_WINDOW;
        let phase = if let Some(DisableKind::DisableRequested { started_at }) = disable {
            expires = requested_ctx.map_or(started_at, |c| c.attempt_started_at)
                + STOPPED_DISABLE_REQUEST_LIFETIME;
            if now >= expires {
                return Err(ArmDriverError::DisableRequestExpired);
            }
            if self.evaluate_rest_pose_gate() == RestPoseGateStatus::RefusedNonRest {
                return Err(ArmDriverError::TorqueOffWouldDrop);
            }
            Phase::Actuate
        } else if protective {
            Phase::Actuate
        } else {
            if !self.config.calibrated || !self.is_feedback_valid() || self.has_hardware_fault() {
                return Err(ArmDriverError::ProtocolStatic(
                    "FEETECH_ENABLE_POSE_UNVERIFIED",
                ));
            }
            Phase::Preseed
        };
        let (deadline, lease) = if let Some(ctx) = requested_ctx {
            if ctx.park.is_some() {
                (None, ctx.lease_gen)
            } else {
                (self.rt.disable_authority.0, ctx.lease_gen.or(self.rt.disable_authority.1))
            }
        } else if disable.is_some() {
            self.rt.disable_authority
        } else {
            self.rt.enable_authority
        };
        let stop = self.current_stop_stamp();
        let mut fence = TxFence::motion_or_enable(Some(stop), lease, deadline);
        if disable.is_some() {
            fence.check_aborted = false;
        }
        if let Some((e, s)) = park {
            self.client_park_stop_check(e, s)?;
        }
        self.rt_cancel_read();
        let mask = self.axis_mask();
        self.rt.sequence.invalidate(mask);
        self.rt.finished = None;
        if let Some(ctx) = requested_ctx {
            self.rt.disable_keys.commit_started(ctx);
        } else {
            self.rt.disable_keys.retire();
        }
        self.rt.transition = Some(Transition {
            disable,
            phase,
            expires,
            fence,
            park,
            mask,
            retry_after: None,
            requested_ctx,
        });
        if protective {
            self.line.set_hold_owed(false);
            self.rt.hold_wait_since = None;
            self.rt_protective(now + UNIT)?;
        }
        Ok(TorqueProgress::Pending { wake: now })
    }

    pub(in crate::driver::bus_servo) fn rt_poll_torque(
        &mut self,
        deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let active_requested = self.rt.transition.map(|job| job.requested_ctx);
        if let PollKeyDecision::Terminal(outcome) =
            self.rt.disable_keys.evaluate_poll(active_requested)?
        {
            return Ok(TorqueProgress::Done(outcome));
        }
        let polled_requested_ctx = self.rt.transition.and_then(|job| job.requested_ctx);
        if polled_requested_ctx.is_none() {
            if let Some(outcome) = self.rt.finished.take() {
                return Ok(TorqueProgress::Done(outcome));
            }
        }
        let cutoff = self.tx_release_deadline;
        self.line
            .set_tx_release_deadline(Some(cutoff.map_or(deadline, |d| d.min(deadline))));
        let intake = self.rt_intake();
        self.line.set_tx_release_deadline(cutoff);
        intake?;
        self.rt_finalize();
        if let Some(ctx) = polled_requested_ctx {
            if self.rt.transition.is_none() {
                if let Some(outcome) = self.rt.disable_keys.terminal_outcome_for(ctx) {
                    return Ok(TorqueProgress::Done(outcome));
                }
            }
        } else if let Some(outcome) = self.rt.finished.take() {
            return Ok(TorqueProgress::Done(outcome));
        }
        if self.rt.transition.is_some_and(Transition::protective) {
            self.rt_protective(deadline)?;
        }
        let Some(job) = self.rt.transition else {
            return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
        };
        let wake = (self.clock_now() + UNIT).min(job.expires);
        Ok(TorqueProgress::Pending { wake })
    }

    fn rt_finalize(&mut self) {
        let Some(job) = self.rt.transition else {
            return;
        };
        let now = self.clock_now();
        let expired = now >= job.expires;
        let confirmed = !expired
            && matches!(job.phase, Phase::Verify)
            && (0..self.servo_ids.len())
                .all(|axis| self.rt_torque_verified(axis, job.target(), now));
        if confirmed || expired {
            self.rt_cancel_read();
            self.rt.transition = None;
            let outcome = if confirmed {
                TorqueOutcome::Confirmed
            } else {
                TorqueOutcome::Unconfirmed
            };
            if let Some(ctx) = job.requested_ctx {
                self.rt.disable_keys.record_terminal(ctx, outcome);
            } else {
                self.rt.finished = Some(outcome);
            }
            if confirmed {
                self.torque_enable_commanded = job.disable.is_none();
                self.rt.enable_dispatched = job.disable.is_none();
                self.disable_dispatched_mask = 0;
                if job.disable.is_none() {
                    for axis in 0..self.servo_ids.len() {
                        let at = self.rt.sequence.evidence(axis).at;
                        if let Some(at) = at {
                            self.record_reported_enable(axis, 1, at);
                            self.rt.position_authority[axis] = PositionAuthority::Ready;
                        }
                    }
                } else {
                    self.rt
                        .position_authority
                        .fill(PositionAuthority::Unverified);
                }
            }
        }
    }

    fn rt_protective(&mut self, deadline: Instant) -> Result<(), ArmDriverError> {
        let Some(job) = self.rt.transition else {
            return Ok(());
        };
        if self.rt.read_active
            || !job.protective()
            || job.retry_after.is_some_and(|at| self.clock_now() < at)
        {
            return Ok(());
        }
        let mut mask = job.mask;
        if matches!(job.phase, Phase::Verify) {
            for axis in 0..self.servo_ids.len() {
                let evidence = self.rt.sequence.evidence(axis);
                if evidence.state == TorqueReg::Off && evidence.reads > 0 {
                    mask &= !(1 << axis);
                }
            }
        }
        if mask != 0 {
            self.rt_write_torque(job, mask, Some(deadline))?;
        }
        Ok(())
    }

    fn rt_write_torque(
        &mut self,
        job: Transition,
        mask: u64,
        deadline: Option<Instant>,
    ) -> Result<(), ArmDriverError> {
        let class = if job.protective() {
            TxClass::TorqueOffProtective
        } else if job.disable.is_some() {
            match self.evaluate_rest_pose_gate() {
                RestPoseGateStatus::Confirmed => {}
                RestPoseGateStatus::RefusedNonRest => {
                    return Err(ArmDriverError::TorqueOffWouldDrop)
                }
                _ => return Ok(()),
            }
            TxClass::TorqueOffRequested
        } else {
            return Err(ArmDriverError::ProtocolStatic(
                "FEETECH_DISABLE_KIND_MISSING",
            ));
        };
        let value = 0;
        let mut packet = [0; 8 + MAX_DOF * 2];
        let mut end = 7;
        packet[..7].copy_from_slice(&[
            0xff,
            0xff,
            feetech::BROADCAST_ID,
            0,
            feetech::INST_SYNC_WRITE,
            feetech::REG_TORQUE_ENABLE,
            1,
        ]);
        for (axis, &id) in self.servo_ids.iter().enumerate() {
            if mask & (1 << axis) != 0 {
                packet[end] = id;
                packet[end + 1] = value;
                end += 2;
            }
        }
        packet[3] = (end - 3) as u8;
        packet[end] = feetech::calculate_checksum(packet[2], packet[3], packet[4], &packet[5..end]);
        let mut deadline = deadline.map_or(job.expires, |d| d.min(job.expires));
        if !job.protective() {
            let Some(gate) = &self.stopped_disable_gate else {
                return Err(ArmDriverError::TorqueOffWouldDrop);
            };
            for &axis in gate.arm_joint_indices() {
                let window = &self.rest_pose_window[axis];
                let mut expire = self.last_feedback_instant[axis]
                    .map(|at| at + STOPPED_DISABLE_FEEDBACK_MAX_AGE);
                for &sample in window
                    .samples
                    .iter()
                    .take(usize::from(window.len))
                    .rev()
                    .skip(2)
                {
                    if let Some(at) = sample.filter(|&at| {
                        window.last_rx().is_some_and(|last| {
                            last.saturating_duration_since(at) >= EVIDENCE_WINDOW_MIN_SPAN
                        })
                    }) {
                        expire = expire
                            .map(|current| current.min(at + STOPPED_DISABLE_FEEDBACK_MAX_AGE));
                        break;
                    }
                }
                let Some(expire) = expire else {
                    return Ok(());
                };
                deadline = deadline.min(expire);
            }
        }
        match self.rt_submit(
            class,
            &packet[..=end],
            job.fence,
            job.park,
            Some(deadline),
            false,
        ) {
            Tx::Proven { at } | Tx::Unproven { at } => {
                self.rt.sequence.invalidate(mask);
                for axis in 0..self.servo_ids.len() {
                    if mask & (1 << axis) != 0 {
                        self.reported_enable[axis] = None;
                        self.last_enable_confirmed[axis] = None;
                        self.rt.position_authority[axis] = PositionAuthority::Unverified;
                    }
                }
                if job.disable.is_some() {
                    self.disable_dispatched_mask |= mask;
                }
                self.rt.transition = Some(Transition {
                    phase: Phase::Verify,
                    retry_after: Some(at + FIRST_PROOF_WINDOW),
                    ..job
                });
                Ok(())
            }
            Tx::NotSent(reason) => ignore_deferral(reason),
        }
    }

    fn rt_query(&mut self, register: u8, len: u8, mask: u64) -> Result<(), ArmDriverError> {
        let mut ids = [0; MAX_DOF];
        let mut count = 0;
        for (axis, &id) in self.servo_ids.iter().enumerate() {
            if mask & (1 << axis) != 0 {
                ids[count] = id;
                count += 1;
            }
        }
        let mut packet = [0; 8 + MAX_DOF];
        let used = feetech::write_sync_read_slice(&ids[..count], register, len, &mut packet)
            .map_err(ArmDriverError::ProtocolStatic)?;
        let fence = TxFence {
            check_estop_pending: true,
            expected_stop_stamp: Some(self.rt.release_stamp),
            ..TxFence::NONE
        };
        let torque = register == feetech::REG_TORQUE_ENABLE;
        let class = if torque {
            TxClass::TorqueRead
        } else {
            TxClass::Read
        };
        let deadline = self.rt.transition.map(|job| job.expires);
        let tx = self.rt_submit(class, &packet[..used], fence, None, deadline, true);
        if register == feetech::REG_TORQUE_ENABLE {
            match tx {
                Tx::Proven { at } => {
                    if self.rt.sequence.attempt(at, mask) != Some(len) {
                        self.line.finish_exchange(false);
                        return Err(ArmDriverError::ProtocolStatic(
                            "FEETECH_TORQUE_SEQUENCE_MISMATCH",
                        ));
                    }
                    self.rt.read_active = true;
                }
                Tx::Unproven { at } => {
                    self.rt.sequence.attempt(at, mask);
                    self.rt.sequence.abort();
                }
                Tx::NotSent(_) => {}
            }
        }
        match tx {
            Tx::NotSent(reason) => ignore_deferral(reason),
            _ => Ok(()),
        }
    }

    fn rt_relock_step(&mut self) -> Result<(), ArmDriverError> {
        let count = self.servo_ids.len();
        let Some(axis) = self.rt.relock_written.or_else(|| {
            (0..count)
                .map(|offset| (self.poll_cursor + offset) % count)
                .find(|&axis| self.relock_mask & (1 << axis) != 0)
        }) else {
            return Ok(());
        };
        let id = self.servo_ids[axis];
        let fence = TxFence {
            check_estop_pending: true,
            expected_stop_stamp: Some(self.rt.release_stamp),
            ..TxFence::NONE
        };
        // Leave time for old single-byte commissioning replies to retire
        // before a register-1 reply can clear the outstanding lock debt.
        if self.rt.sequence.next_len(self.clock_now()).is_none() {
            return Ok(());
        }
        let verify = self.rt.relock_written == Some(axis);
        let packet = if verify {
            feetech::build_read_array(id, feetech::REG_LOCK, 1)
        } else {
            let mut packet = [
                0xff,
                0xff,
                id,
                4,
                feetech::INST_WRITE,
                feetech::REG_LOCK,
                1,
                0,
            ];
            packet[7] = feetech::calculate_checksum(id, 4, feetech::INST_WRITE, &packet[5..7]);
            packet
        };
        let before = self.line.usage().1;
        let result = self.rt_submit(TxClass::Read, &packet, fence, None, None, true);
        if self.line.usage().1 != before {
            if !verify && matches!(result, Tx::Proven { .. }) {
                self.rt.relock_written = Some(axis);
            } else {
                self.poll_cursor = (axis + 1) % count;
                self.rt.relock_written = None;
            }
        }
        match result {
            Tx::NotSent(reason) => ignore_deferral(reason),
            _ => Ok(()),
        }
    }

    // Do not let a stream of sequenced replies that bypass position quarantine
    // steal the next clean bus opportunity from pose or EEPROM readback.
    fn rt_background(&mut self) -> Result<(), ArmDriverError> {
        // Let the wire settle after an incomplete read. Another background
        // torque query could otherwise keep refreshing a silent axis's quiet
        // period and block position output for every other axis.
        if self.line.is_quarantined() {
            return Ok(());
        }
        let now = self.clock_now();
        let awaiting = self.rt.position_authority[..self.servo_ids.len()]
            .iter()
            .enumerate()
            .fold(0, |mask, (axis, authority)| {
                if matches!(authority, PositionAuthority::AwaitingReadback { deadline } if now < *deadline) {
                    mask | (1 << axis)
                } else {
                    mask
                }
            });
        if let Some(len) = self.rt.sequence.next_len(now).filter(|_| awaiting != 0) {
            self.rt_query(feetech::REG_TORQUE_ENABLE, len, awaiting)?;
            if self.line.has_exchange() && (!self.rt_pump(true)? || self.line.has_exchange()) {
                return Ok(());
            }
            self.rt.next_torque_poll = Some(now + TORQUE_POLL);
        }
        let before = self.line.usage().1;
        if !self.rt.pose_owed {
            let result = if self.relock_mask != 0 {
                self.rt_relock_step()
            } else if self.rt.transition.is_none()
                && self.rt.next_torque_poll.is_none_or(|at| now >= at)
            {
                if let Some(len) = self.rt.sequence.next_len(now) {
                    let result = self.rt_query(feetech::REG_TORQUE_ENABLE, len, self.axis_mask());
                    if self.line.usage().1 != before {
                        self.rt.next_torque_poll = Some(now + TORQUE_POLL);
                    }
                    result
                } else {
                    Ok(())
                }
            } else {
                Ok(())
            };
            let attempted = self.line.usage().1 != before;
            self.rt.pose_owed = attempted;
            result?;
            if attempted && (!self.rt_pump(true)? || self.line.has_exchange()) {
                return Ok(());
            }
        }
        let before = self.line.usage().1;
        let result = self.rt_query(feetech::REG_PRESENT_POSITION, 8, self.axis_mask());
        if self.line.usage().1 != before {
            self.rt.pose_owed = false;
        }
        result?;
        if self.line.has_exchange() {
            self.rt_pump(true)?;
        }
        Ok(())
    }

    fn rt_preseed(&mut self, job: Transition) -> Result<(), ArmDriverError> {
        if !self.is_feedback_valid() || self.has_hardware_fault() {
            return Err(ArmDriverError::ProtocolStatic(
                "FEETECH_ENABLE_POSE_UNVERIFIED",
            ));
        }
        let mut positions = [(0, 0); MAX_DOF];
        for (axis, (id, raw)) in positions.iter_mut().enumerate().take(self.servo_ids.len()) {
            *id = self.servo_ids[axis];
            *raw = self.rt_position(axis, self.cached_states[axis].position)?;
        }
        let pose_deadline = self
            .last_feedback_instant
            .iter()
            .flatten()
            .copied()
            .min()
            .map(|at| at + TORQUE_FRESH)
            .ok_or(ArmDriverError::ProtocolStatic(
                "FEETECH_ENABLE_POSE_UNVERIFIED",
            ))?;
        let mut fence = job.fence;
        let deadline = pose_deadline.min(job.expires);
        fence.authority_deadline = Some(
            fence
                .authority_deadline
                .map_or(deadline, |d| d.min(deadline)),
        );
        let tx = self.rt_goal(
            TxClass::TorqueOn,
            &positions[..self.servo_ids.len()],
            job.mask,
            fence,
        )?;
        match tx {
            // On this STS3215, writing measured GOAL_POSITION is itself the
            // enable. Only two subsequent sequenced reads can confirm it.
            Tx::Proven { .. } | Tx::Unproven { .. } => {
                self.reported_enable.fill(None);
                self.last_enable_confirmed.fill(None);
                self.rt
                    .position_authority
                    .fill(PositionAuthority::Unverified);
                self.rt.enable_dispatched = true;
                self.torque_enable_commanded = true;
                self.disable_dispatched_mask = 0;
                if matches!(tx, Tx::Proven { .. }) {
                    self.rt.transition = Some(Transition {
                        phase: Phase::Verify,
                        ..job
                    });
                }
                Ok(())
            }
            Tx::NotSent(reason) => ignore_deferral(reason),
        }
    }

    fn rt_position(&self, axis: usize, position: f32) -> Result<u16, ArmDriverError> {
        let calibration = self
            .config
            .joints
            .get(axis)
            .ok_or(ArmDriverError::ProtocolStatic(
                "FEETECH_CALIBRATION_MISSING",
            ))?;
        let range = self.effective_ranges[axis];
        calibration
            .try_rt_target_steps(position, range)
            .ok_or(ArmDriverError::ProtocolStatic(
                "FEETECH_POSITION_OUT_OF_RANGE",
            ))
    }

    fn rt_goal(
        &mut self,
        class: TxClass,
        positions: &[(u8, u16)],
        mask: u64,
        fence: TxFence,
    ) -> Result<Tx, ArmDriverError> {
        let mut packet = std::mem::take(&mut self.hold_sync_pkt_buf);
        let built = feetech::write_sync_write_positions_into(positions, &mut packet);
        let tx = match built {
            Ok(()) => Ok(self.rt_submit(class, &packet, fence, None, None, false)),
            Err(_) => Err(ArmDriverError::ProtocolStatic(
                "FEETECH_GOAL_PACKET_INVALID",
            )),
        };
        self.hold_sync_pkt_buf = packet;
        if let Ok(Tx::Proven { at } | Tx::Unproven { at }) = tx.as_ref() {
            self.rt.sequence.invalidate(mask);
            for &(id, raw) in positions {
                let Some(axis) = self.servo_ids.iter().position(|&servo| servo == id) else {
                    continue;
                };
                let proven = matches!(tx, Ok(Tx::Proven { .. }));
                if matches!(class, TxClass::Hold | TxClass::Motion) {
                    self.rt.position_authority[axis] = PositionAuthority::AwaitingReadback {
                        deadline: *at + TORQUE_FRESH,
                    };
                }
                let repeated_rest_hold = proven
                    && class == TxClass::Hold
                    && self.rt.last_goal_steps[axis] == Some(raw)
                    && self.cached_raw_steps[axis] == i32::from(raw)
                    && self.last_feedback_instant[axis].is_some_and(|sample| {
                        at.saturating_duration_since(sample) < STOPPED_DISABLE_FEEDBACK_MAX_AGE
                    });
                self.rt.last_goal_steps[axis] = proven.then_some(raw);
                if !repeated_rest_hold {
                    self.last_motion_write_at[axis] = Some(*at);
                    self.rest_pose_window[axis].reset();
                }
            }
        }
        tx
    }

    pub(in crate::driver::bus_servo) fn rt_output(
        &mut self,
        requested: u64,
        targets: &[JointTarget],
        hold: bool,
    ) -> Result<HoldPassReport, ArmDriverError> {
        if targets.len() != self.servo_ids.len() || !self.rt_available() {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.servo_ids.len(),
                actual: targets.len(),
            });
        }
        let mut report = HoldPassReport::empty(self.servo_ids.len());
        let excluded = self
            .rt
            .transition
            .filter(|job| job.protective() || matches!(job.phase, Phase::Verify))
            .map_or(0, |job| job.mask)
            | self.disable_dispatched_mask;
        let intended = requested & self.axis_mask() & !excluded;
        let now = self.clock_now();
        let enabled = self
            .reported_enable
            .iter()
            .enumerate()
            .fold(0, |mask, (axis, state)| {
                let fresh_on = *state == Some(1)
                    && self.rt.position_authority[axis] == PositionAuthority::Ready
                    && self.last_enable_confirmed[axis]
                        .is_some_and(|at| now.saturating_duration_since(at) < TORQUE_FRESH);
                mask | if self.torque_enable_commanded && fresh_on {
                    1 << axis
                } else {
                    0
                }
            });
        for axis in 0..report.dof {
            if requested & !(intended & enabled) & (1 << axis) != 0
                && self.reported_enable[axis] != Some(0)
            {
                report.joint_status[axis] = JointHoldStatus::UnheldNoVerifiedMode;
            }
        }
        let mask = intended & enabled;
        let requested_mask = requested & self.axis_mask();
        if !hold && (mask != requested_mask || self.rt.pending()) {
            report.outcome = output_wait(
                &mut self.rt.motion_wait_since,
                requested_mask.count_ones() as usize,
                now,
            );
            return Ok(report);
        }
        if mask == 0 {
            if hold {
                self.line.set_hold_owed(false);
                let unavailable = report.joint_status[..report.dof]
                    .iter()
                    .filter(|&&status| status == JointHoldStatus::UnheldNoVerifiedMode)
                    .count();
                report.outcome = output_wait(&mut self.rt.hold_wait_since, unavailable, now);
            }
            return Ok(report);
        }
        let mut positions = [(0, 0); MAX_DOF];
        let mut count = 0;
        let mut sent_mask = 0;
        for (axis, target) in targets.iter().enumerate() {
            if mask & (1 << axis) == 0 {
                continue;
            }
            let fresh = self.fresh_measured_position_for(axis, STOPPED_DISABLE_FEEDBACK_MAX_AGE);
            let position = if !target.position.is_finite() && hold {
                fresh.unwrap_or(f32::NAN)
            } else {
                target.position
            };
            let raw = match self.rt_position(axis, position) {
                Ok(raw) => raw,
                Err(_) if hold => {
                    report.joint_status[axis] = JointHoldStatus::UnheldNoFreshFeedback;
                    continue;
                }
                Err(err) => return Err(err),
            };
            positions[count] = (self.servo_ids[axis], raw);
            count += 1;
            sent_mask |= 1 << axis;
            report.joint_status[axis] = if fresh.is_none() {
                JointHoldStatus::HeldStaleTarget
            } else {
                JointHoldStatus::Held
            };
        }
        if count == 0 {
            self.line.set_hold_owed(false);
            report.outcome = output_wait(
                &mut self.rt.hold_wait_since,
                mask.count_ones() as usize,
                now,
            );
            return Ok(report);
        }
        let class = if hold { TxClass::Hold } else { TxClass::Motion };
        let mut fence = TxFence::motion_or_enable(
            Some(self.rt.release_stamp),
            if hold { None } else { self.rt.output_lease },
            None,
        );
        fence.check_aborted = !hold;
        fence.authority_deadline = self
            .last_enable_confirmed
            .iter()
            .enumerate()
            .filter(|(axis, _)| sent_mask & (1 << axis) != 0)
            .filter_map(|(_, &at)| at)
            .min()
            .map(|at| at + TORQUE_FRESH);
        let tx = self.rt_goal(class, &positions[..count], sent_mask, fence)?;
        if let Tx::NotSent(reason) = tx {
            ignore_deferral(reason)?;
        }
        let now = self.clock_now();
        let wait = if hold {
            &mut self.rt.hold_wait_since
        } else {
            &mut self.rt.motion_wait_since
        };
        report.sent_any = matches!(tx, Tx::Proven { .. });
        if report.sent_any {
            if !hold {
                self.rt.target_sent = sent_mask;
            }
        } else {
            for axis in 0..report.dof {
                if sent_mask & (1 << axis) != 0 {
                    report.joint_status[axis] = JointHoldStatus::Queued;
                }
            }
        }
        let unsent = report.joint_status[..report.dof]
            .iter()
            .filter(|&&state| {
                matches!(
                    state,
                    JointHoldStatus::Queued
                        | JointHoldStatus::UnheldNoFreshFeedback
                        | JointHoldStatus::UnheldNoVerifiedMode
                )
            })
            .count();
        report.outcome = output_wait(wait, unsent, now);
        if hold {
            self.line.set_hold_owed(!report.sent_any);
        }
        Ok(report)
    }

    pub(in crate::driver::bus_servo) fn rt_receive_until(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        let cutoff = self.tx_release_deadline;
        self.line
            .set_tx_release_deadline(Some(cutoff.map_or(deadline, |d| d.min(deadline))));
        self.line.tighten_rx(max_rx);
        let result = self.rt_receive(out, max_rx);
        self.line.set_tx_release_deadline(cutoff);
        result
    }

    fn rt_receive(
        &mut self,
        out: &mut Vec<JointState>,
        max_rx: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        if out.capacity() < self.cached_states.len() {
            return Err(ArmDriverError::ProtocolStatic(
                "FEETECH_FEEDBACK_BUFFER_TOO_SMALL",
            ));
        }
        let before = self.line.usage().0;
        let drained = if max_rx == 0 {
            false
        } else {
            self.rt_intake()?
        };
        out.clear();
        out.extend_from_slice(&self.cached_states);
        Ok((self.line.usage().0.saturating_sub(before), !drained))
    }

    pub(in crate::driver::bus_servo) fn rt_abort_disable(&mut self) -> bool {
        match self.rt.transition {
            None => return true,
            Some(job)
                if job.disable.is_none()
                    || job.protective()
                    || matches!(job.phase, Phase::Verify) =>
            {
                return false
            }
            Some(_) => {}
        }
        self.rt.transition = None;
        self.rt.finished = None;
        self.rt.disable_keys.retire();
        true
    }
}

fn output_wait(wait: &mut Option<Instant>, missing: usize, now: Instant) -> TxBatchOutcome {
    if missing == 0 {
        *wait = None;
        TxBatchOutcome::Complete
    } else if now.saturating_duration_since(*wait.get_or_insert(now)) >= STALL {
        TxBatchOutcome::Expired {
            dropped: missing,
            pending: 0,
        }
    } else {
        TxBatchOutcome::Deferred { pending: missing }
    }
}

fn ignore_deferral(reason: TxRefusal) -> Result<(), ArmDriverError> {
    match reason {
        TxRefusal::Fence | TxRefusal::Io(BoundedIoError::Fenced) => {
            Err(ArmDriverError::EstopInhibited)
        }
        TxRefusal::Io(BoundedIoError::QueueNotEmpty | BoundedIoError::BudgetExhausted) => Ok(()),
        TxRefusal::Io(err) => Err(serial_io(err)),
        _ => Ok(()),
    }
}

fn serial_io(err: BoundedIoError) -> ArmDriverError {
    ArmDriverError::ProtocolStatic(err.static_code())
}

impl<T: Transport> RtDriverExt for FeetechArmDriver<T> {
    fn min_tx_per_release(&self) -> u32 {
        u32::from(MAX_TX)
    }

    fn rt_io_bounds(&self) -> RtIoBounds {
        let mut exempt_tx = [ExemptTxBound::default(); ExemptTxClass::COUNT];
        exempt_tx[ExemptTxClass::ProtectiveDisable as usize] = ExemptTxBound {
            max_attempts: 1,
            may_cross_cutoff: true,
        };
        RtIoBounds {
            unit: IoUnit::SerialTransaction,
            max_tx_per_release: MAX_TX,
            max_rx_per_release: MAX_RX,
            worst_unit_time: UNIT,
            axis_watchdog: None,
            stall_limit: STALL,
            evidence_reads_required: 2,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, mut io: ReleaseIo) {
        self.rt_set_mode(true);
        self.rt.release_stamp = self.current_stop_stamp();
        self.rt.torque_status.fill(0);
        self.rt.target_sent = 0;
        self.begin_control_release(io.release_seq);
        self.tx_release_deadline = None;
        io.tx_remaining = io.tx_remaining.min(MAX_TX);
        io.rx_remaining = io.rx_remaining.min(MAX_RX);
        self.line.begin_release(io);
    }

    fn service_post_output(&mut self) -> Result<(), ArmDriverError> {
        if let Some(ctx) = self.rt.transition.and_then(|job| job.requested_ctx) {
            self.rt.disable_keys.validate_active_scope(ctx)?;
        }
        self.rt_finalize();
        if !self.rt_pump(true)? || self.line.has_exchange() {
            return Ok(());
        }
        self.rt_finalize();
        if let Some(job) = self.rt.transition {
            match job.phase {
                Phase::Preseed if self.relock_mask != 0 => {}
                Phase::Preseed => {
                    let result = self.rt_preseed(job);
                    if result.is_err() {
                        self.rt.transition = None;
                        self.rt.finished = Some(TorqueOutcome::Unconfirmed);
                    }
                    return result;
                }
                Phase::Actuate if !job.protective() => {
                    if let Err(err) = self.rt_write_torque(job, job.mask, None) {
                        self.rt.transition = None;
                        if let Some(ctx) = job.requested_ctx {
                            self.rt
                                .disable_keys
                                .record_terminal(ctx, TorqueOutcome::Unconfirmed);
                        } else {
                            self.rt.finished = Some(TorqueOutcome::Unconfirmed);
                        }
                        return Err(err);
                    }
                    if self
                        .rt
                        .transition
                        .is_some_and(|j| matches!(j.phase, Phase::Verify))
                    {
                        return Ok(());
                    }
                }
                Phase::Verify => {
                    let now = self.clock_now();
                    if let Some(len) = self.rt.sequence.next_len(now) {
                        let mut mask = job.mask;
                        for axis in 0..self.servo_ids.len() {
                            if self.rt_torque_verified(axis, job.target(), now) {
                                mask &= !(1 << axis);
                            }
                        }
                        if mask == 0 {
                            return Ok(());
                        }
                        self.rt_query(feetech::REG_TORQUE_ENABLE, len, mask)?;
                        if self.line.has_exchange() {
                            self.rt_pump(true)?;
                            self.rt_finalize();
                        }
                        return Ok(());
                    }
                }
                Phase::Actuate => {}
            }
        }
        self.rt_background()
    }

    fn read_executor_step2_feedback(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
    ) -> Option<Result<(u16, bool), ArmDriverError>> {
        Some(self.rt_receive_until(out, deadline, MAX_RX))
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.tx_release_deadline = None;
        self.rt.disable_keys.clear_installed();
        self.line.end_release()
    }

    fn metered_release_usage(&self) -> Option<(u16, u16)> {
        Some(self.line.usage())
    }

    fn tighten_release_allowance(&mut self, rx_remaining: u16, tx_remaining: u16) -> bool {
        self.line.tighten(rx_remaining, tx_remaining);
        true
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let count = out.len().min(self.servo_ids.len());
        for (axis, entry) in out.iter_mut().take(count).enumerate() {
            *entry = self.rt.sequence.evidence(axis);
        }
        count
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let mask = self.axis_mask();
        let report = self.rt_output(mask, hold, true)?;
        let unsent = report.joint_status[..report.dof].iter().enumerate().fold(
            0u64,
            |bits, (axis, status)| match status {
                JointHoldStatus::SkippedOff
                | JointHoldStatus::Held
                | JointHoldStatus::HeldStaleTarget => bits,
                _ => bits | 1 << axis,
            },
        );
        Ok(match report.outcome {
            TxBatchOutcome::Expired { .. } => StopOutput::Stalled {
                axis: unsent.trailing_zeros() as u8,
            },
            _ if unsent != 0 => StopOutput::Deferred {
                unsent_mask: unsent,
            },
            _ => StopOutput::Sent {
                mask: report.joint_status[..report.dof].iter().enumerate().fold(
                    0u64,
                    |bits, (axis, state)| {
                        if matches!(
                            state,
                            JointHoldStatus::Held | JointHoldStatus::HeldStaleTarget
                        ) {
                            bits | 1 << axis
                        } else {
                            bits
                        }
                    },
                ),
            },
        })
    }
}

impl<T: Transport> BoundedTxExt for FeetechArmDriver<T> {
    fn set_enable_authority(&mut self, deadline: Option<Instant>, lease: Option<u64>) {
        self.rt.enable_authority = (deadline, lease);
    }

    fn set_disable_authority(&mut self, deadline: Option<Instant>, lease: Option<u64>) {
        self.rt.disable_authority = (deadline, lease);
    }

    fn set_requested_disable_context(&mut self, ctx: Option<RequestedDisableContext>) {
        self.rt.disable_keys.set_installed(ctx);
    }

    fn set_output_lease_gen(&mut self, lease: u64) {
        self.rt.output_lease = (lease != 0).then_some(lease);
    }

    fn last_target_tx_sent_mask(&self) -> u64 {
        self.rt.target_sent
    }

    fn discard_pending_tx(&mut self) {
        self.line.set_hold_owed(false);
        self.rt.hold_wait_since = None;
        self.rt.motion_wait_since = None;
    }
}
