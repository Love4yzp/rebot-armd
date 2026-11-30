//! Metered STS3215 executor adapter. The line owns TX admission and all RX attribution.

use std::time::{Duration, Instant};

use crate::driver::ext::RequestedDisableContext;
use crate::driver::rt_contract::{
    AxisIsolationState, AxisPositionInhibit, ExemptTxBound, ExemptTxClass, IoUnit, RtAdmissionMetrics, RecoveryPreseedAuthorization, ReleaseIo, ReleaseIoUsed, ReleaseSchedule, RtDriverExt,
    RtIoBounds, StopOutput, TorqueEvidence, TorqueReg, RECOVERY_DISARM_REQUIRED,
    RECOVERY_REST_REQUIRED, RECOVERY_UNCONFIRMED,
};
use crate::driver::*;
use crate::model::JointState;
use crate::protocol::feetech;
use crate::rt_core::mailbox::MAX_DOF;
use crate::transport::{BoundedIoError, Transport};

use super::line_shapes::EchoMode;
use super::disable_key::{BeginKeyDecision, PollKeyDecision, RequestedDisableKeyState};
use super::line_types::{FenceSources, RxSinkBuf, Tx, TxClass, TxFence, TxRefusal};
use super::rt_dispatch::query_tx_class;
use super::torque_sequence::TorqueSequence;

mod disable_write;

const MAX_TX: u16 = 3;
const MAX_RX: u16 = 64;
const UNIT: Duration = Duration::from_micros(3500);
pub(super) const STALL: Duration = Duration::from_millis(100);
const TORQUE_POLL: Duration = Duration::from_millis(40);
pub(super) const SCHEDULED_TORQUE_POLL: Duration = Duration::from_millis(80);
const TORQUE_FRESH: Duration = Duration::from_millis(100);
const FIRST_PROOF_WINDOW: Duration = Duration::from_millis(40);
const TORQUE_WINDOW: Duration = Duration::from_millis(500);

#[derive(Clone, Copy)]
enum Phase {
    ScheduledRest,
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
    recovery: Option<RecoveryPreseedAuthorization>,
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
pub(super) enum LegacyGoalProof {
    Unverified,
    Ready,
    AwaitingReadback { deadline: Instant },
}

pub(in crate::driver::bus_servo) struct FeetechRt {
    pub(super) legacy_goal_proof: [LegacyGoalProof; MAX_DOF],
    pub(super) authority: super::authority::Authority,
    pub(super) torque_status: [u8; MAX_DOF],
    pub(in crate::driver::bus_servo) active: bool,
    pub(super) sequence: TorqueSequence,
    pub(super) schedule: super::schedule::Schedule,
    read_active: bool,
    pub(super) next_torque_poll: Option<Instant>,
    pub(super) relock_written: Option<usize>,
    pose_owed: bool,
    pub(in crate::driver::bus_servo) enable_dispatched: bool,
    transition: Option<Transition>,
    #[cfg(test)]
    recovery_test_inhibit_mask: u64,
    finished: Option<TorqueOutcome>,
    pub(super) release_stamp: (u64, u64),
    enable_authority: (Option<Instant>, Option<u64>),
    // Staged by the owner and consumed when copied into a new requested transition.
    pub(super) disable_authority: Option<(Option<Instant>, Option<u64>)>,
    pub(super) disable_keys: RequestedDisableKeyState,
    pub(super) output_lease: Option<u64>,
    pub(super) target_sent: u64,
    last_goal_steps: [Option<u16>; MAX_DOF],
    motion_wait_since: Option<Instant>,
    hold_wait_since: Option<Instant>,
}

impl FeetechRt {
    pub(in crate::driver::bus_servo) fn new() -> Self {
        Self {
            legacy_goal_proof: [LegacyGoalProof::Unverified; MAX_DOF],
            authority: super::authority::Authority::default(),
            torque_status: [0; MAX_DOF],
            active: false,
            sequence: TorqueSequence::new(),
            schedule: super::schedule::Schedule::default(),
            read_active: false,
            next_torque_poll: None,
            relock_written: None,
            pose_owed: true,
            enable_dispatched: false,
            transition: None,
            #[cfg(test)]
            recovery_test_inhibit_mask: 0,
            finished: None,
            release_stamp: (0, 0),
            enable_authority: (None, None),
            disable_authority: None,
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
        self.line.set_echo_mode(EchoMode::from_option(self.tx_echo));
        let authority = std::mem::take(&mut self.rt.authority);
        self.rt = FeetechRt::new();
        self.rt.authority = authority;
        self.rt.active = active;
        if active {
            self.reported_enable.fill(None);
            self.last_enable_confirmed.fill(None);
        }
        self.rt.sequence.reset(self.clock_now());
    }

    pub(super) fn rt_expects_on(&self, axis: usize) -> bool {
        self.torque_enable_commanded && self.disable_dispatched_mask & (1 << axis) == 0
            && self.rt.transition.is_none_or(|job| job.disable.is_none())
    }

    pub(super) fn axis_mask(&self) -> u64 {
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
        self.rt.transition.is_none() && self.rt_whole_arm_off()
    }

    fn rt_whole_arm_off(&self) -> bool {
        let now = self.clock_now();
        !self.rt.enable_dispatched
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
            self.rt_apply_attributed_frame(frame);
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

    pub(super) fn rt_publish_torque(&mut self) {
        let now = self.clock_now();
        if self.rt.transition.is_some_and(|job| now >= job.expires) {
            return;
        }
        for axis in 0..self.servo_ids.len() {
            let e = self.rt.sequence.evidence(axis);
            if e.reads == 0 || e.request_seq <= e.last_torque_tx_seq {
                continue;
            }
            if let (TorqueReg::Off, 2.., Some(at)) = (e.state, e.reads, e.at) {
                if self.last_enable_confirmed[axis] != Some(at) {
                    self.record_reported_enable(axis, 0, at);
                }
                continue;
            }
            if e.state != TorqueReg::On || self.rt.schedule.enabled() {
                continue;
            }
            let Some(at) = self.rt.sequence.latest_at(axis) else { continue };
            let authority = &mut self.rt.legacy_goal_proof[axis];
            let deadline = match *authority {
                LegacyGoalProof::AwaitingReadback { deadline } => Some(deadline),
                LegacyGoalProof::Ready => {
                    if self.last_enable_confirmed[axis] == Some(at) {
                        continue;
                    }
                    self.last_enable_confirmed[axis].map(|at| at + TORQUE_FRESH)
                }
                LegacyGoalProof::Unverified => continue,
            };
            if deadline.is_none_or(|deadline| at >= deadline) || now >= at + TORQUE_FRESH {
                *authority = LegacyGoalProof::Unverified;
                continue;
            }
            *authority = LegacyGoalProof::Ready;
            self.record_reported_enable(axis, 1, at);
        }
    }

    fn rt_disable_entry_ctx(&mut self) -> Result<RequestedDisableContext, ArmDriverError> {
        let result = self.rt.disable_keys.require_installed();
        if result.is_err() {
            self.rt.disable_authority = None;
        }
        result
    }

    pub(in crate::driver::bus_servo) fn rt_start_requested_disable_default(&mut self) -> Result<TorqueProgress, ArmDriverError> {
        let ctx = self.rt_disable_entry_ctx()?;
        self.rt_start_torque(Some(DisableKind::DisableRequested { started_at: ctx.attempt_started_at }), None)
    }

    pub(in crate::driver::bus_servo) fn rt_start_client_park_default(
        &mut self,
        max_rx_frames: Option<u16>,
        expected_stop_gen: Option<u64>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let ctx = self.rt_disable_entry_ctx()?;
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
        self.rt_start_torque_inner(disable, park, None)
    }

    fn rt_start_torque_inner(
        &mut self,
        disable: Option<DisableKind>,
        park: Option<(Option<u64>, Option<u64>)>,
        recovery: Option<RecoveryPreseedAuthorization>,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let staged_disable_authority = if matches!(disable, Some(DisableKind::DisableRequested { .. })) {
            self.rt.disable_authority.take()
        } else {
            self.rt.disable_authority
        };
        if !self.rt_available() { return Err(ArmDriverError::ProtocolStatic("FEETECH_RT_LINE_UNAVAILABLE")); }
        let now = self.clock_now();
        let stop = self.current_stop_stamp();
        let protective = matches!(disable, Some(DisableKind::DisableProtective { .. }));
        if !protective && self.rt.transition.is_some_and(|job| {
            job.protective()
                || matches!(job.phase, Phase::ScheduledRest)
                || (disable.is_none() && job.disable.is_some() && matches!(job.phase, Phase::Verify))
        }) {
            return Err(ArmDriverError::ProtocolStatic("FEETECH_DISABLE_PENDING"));
        }
        let requested_ctx = if let Some(DisableKind::DisableRequested { started_at }) = disable {
            let ctx = self.rt.disable_keys.require_installed()?;
            self.rt_validate_staged_disable_authority(ctx, stop, staged_disable_authority)?;
            self.rt_retire_revoked_disable(stop);
            let active_requested = self.rt.transition.and_then(|job| job.requested_ctx);
            match self.rt.disable_keys.evaluate_begin(ctx, started_at, park, active_requested)? {
                BeginKeyDecision::KeepActive => return self.rt_poll_torque(now + UNIT),
                BeginKeyDecision::RetryActive { ctx, extend_deadline_from } => {
                    return self.rt_retry_active_requested_disable(disable, park, ctx, extend_deadline_from, now);
                }
                BeginKeyDecision::Terminal(outcome) => return Ok(TorqueProgress::Done(outcome)),
                BeginKeyDecision::StartNew(ctx) => Some(ctx),
            }
        } else {
            if self.rt.transition.is_some_and(|job| job.park == park && job.disable == disable && job.recovery == recovery) {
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
            if recovery.is_none() && self.position_inhibit_mask() != 0 {
                return Err(ArmDriverError::ProtocolStatic(crate::model::FEETECH_POSITION_INHIBITED_CODE));
            }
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
                (staged_disable_authority.and_then(|authority| authority.0), ctx.lease_gen)
            }
        } else if disable.is_some() {
            staged_disable_authority.unwrap_or_default()
        } else {
            self.rt.enable_authority
        };
        let mut fence = TxFence::motion_or_enable(Some(stop), lease, deadline);
        if disable.is_some() {
            fence.check_aborted = false;
        }
        if let Some((e, s)) = park {
            self.client_park_stop_check(e, s)?;
        }
        if let Some(authorization) = recovery {
            self.rt_check_recovery(authorization)?;
        }
        self.rt_cancel_read();
        let mask = self.axis_mask();
        if recovery.is_none() {
            self.rt.sequence.invalidate(mask);
        }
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
            recovery,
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
        self.rt_check_scheduled_disable_scope()?;
        let active_requested = self.rt.transition.map(|job| job.requested_ctx);
        let decision = self.rt.disable_keys.evaluate_poll(active_requested)?;
        if let Some(ctx) = self.rt.disable_keys.installed() {
            self.rt_check_disable_or_retire(ctx)?;
        }
        if let PollKeyDecision::Terminal(outcome) = decision {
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
                    self.rt_validate_disable_authority(ctx, self.current_stop_stamp())?;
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

    fn rt_job_fence_is_live(&self, job: Transition, now: Instant) -> bool {
        FenceSources {
            abort_flag: self.abort_flag.as_deref(),
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            client_park_gens: job.park,
            current_lease_gen: None,
        }.check(TxClass::TorqueRead, &job.fence, now, false)
    }

    fn rt_finalize(&mut self) {
        let Some(job) = self.rt.transition else {
            return;
        };
        let now = self.clock_now();
        let expired = now >= job.expires
            || (self.rt.schedule.enabled() && !job.protective()
                && !self.rt_job_fence_is_live(job, now));
        let confirmed = !expired
            && matches!(job.phase, Phase::Verify)
            && (!self.rt.schedule.enabled() || job.disable.is_some() || !self.has_hardware_fault())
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
                    if let Some(recovery) = job.recovery {
                        if self.position_inhibit_mask() == recovery.inhibit_mask {
                            self.rt.authority.clear_inhibits(recovery.inhibit_mask);
                        }
                    }
                    for axis in 0..self.servo_ids.len() {
                        let at = self.rt.sequence.latest_at(axis);
                        if let Some(at) = at {
                            self.record_reported_enable(axis, 1, at);
                            self.rt.legacy_goal_proof[axis] = LegacyGoalProof::Ready;
                        }
                    }
                } else {
                    self.rt
                        .legacy_goal_proof
                        .fill(LegacyGoalProof::Unverified);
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
        let class = query_tx_class(register, len);
        let deadline = self.rt.transition.map(|job| job.expires);
        let tx = self.rt_submit(class, &packet[..used], fence, None, deadline, true);
        if class == TxClass::TorqueRead {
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

    pub(super) fn rt_relock_step(&mut self) -> Result<(), ArmDriverError> {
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
        let awaiting = self.rt.legacy_goal_proof[..self.servo_ids.len()]
            .iter()
            .enumerate()
            .fold(0, |mask, (axis, authority)| {
                if matches!(authority, LegacyGoalProof::AwaitingReadback { deadline } if now < *deadline) {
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

    fn rt_check_recovery(
        &self,
        authorization: RecoveryPreseedAuthorization,
    ) -> Result<Instant, ArmDriverError> {
        if self.current_stop_stamp().1 != authorization.stop_generation
            || self.estop_gate.as_ref().is_some_and(|gate| gate.pending())
        {
            return Err(ArmDriverError::EstopInhibited);
        }
        if authorization.inhibit_mask == 0 || self.position_inhibit_mask() != authorization.inhibit_mask {
            return Err(ArmDriverError::ProtocolStatic(RECOVERY_UNCONFIRMED));
        }
        if !self.rt_whole_arm_off() || self.enable_state() != EnableState::Disabled {
            return Err(ArmDriverError::ProtocolStatic(RECOVERY_DISARM_REQUIRED));
        }
        if self.evaluate_rest_pose_gate() != RestPoseGateStatus::Confirmed
            || !self.feedback_all_within(self.servo_ids.len(), STOPPED_DISABLE_FEEDBACK_MAX_AGE)
        {
            return Err(ArmDriverError::ProtocolStatic(RECOVERY_REST_REQUIRED));
        }
        let off_deadline = (0..self.servo_ids.len())
            .filter_map(|axis| self.rt.sequence.evidence(axis).at)
            .min()
            .map(|at| at + TORQUE_FRESH)
            .ok_or(ArmDriverError::ProtocolStatic(RECOVERY_DISARM_REQUIRED))?;
        let gate = self.stopped_disable_gate.as_ref()
            .ok_or(ArmDriverError::ProtocolStatic(RECOVERY_REST_REQUIRED))?;
        let deadline = self.rt_cap_rest_ancillary_deadline(off_deadline, 0..self.servo_ids.len())
            .filter(|&deadline| self.clock_now() < deadline)
            .ok_or(ArmDriverError::ProtocolStatic(RECOVERY_REST_REQUIRED))?;
        gate.arm_joint_indices().iter().try_fold(deadline, |deadline, &axis| {
            let window = &self.rest_pose_window[axis];
            let last = window.last_rx()
                .ok_or(ArmDriverError::ProtocolStatic(RECOVERY_REST_REQUIRED))?;
            window.samples[..usize::from(window.len)]
                .iter().rev().skip(usize::from(EVIDENCE_WINDOW_SAMPLES - 1)).flatten()
                .find(|&&at| last.saturating_duration_since(at) >= EVIDENCE_WINDOW_MIN_SPAN)
                .map(|&at| deadline.min(at + STOPPED_DISABLE_FEEDBACK_MAX_AGE))
                .ok_or(ArmDriverError::ProtocolStatic(RECOVERY_REST_REQUIRED))
        })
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
        let mut deadline = pose_deadline.min(job.expires);
        if let Some(authorization) = job.recovery {
            deadline = deadline.min(self.rt_check_recovery(authorization)?);
        }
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
                    .legacy_goal_proof
                    .fill(LegacyGoalProof::Unverified);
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

    pub(super) fn rt_position(&self, axis: usize, position: f32) -> Result<u16, ArmDriverError> {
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
            self.rt_record_goal_write(class, positions, mask, *at, matches!(tx, Ok(Tx::Proven { .. })));
        }
        tx
    }

    pub(super) fn rt_record_goal_write(
        &mut self,
        class: TxClass,
        positions: &[(u8, u16)],
        mask: u64,
        at: Instant,
        proven: bool,
    ) {
        self.rt.sequence.invalidate(mask);
        for &(id, raw) in positions {
            let Some(axis) = self.servo_ids.iter().position(|&servo| servo == id) else { continue };
            if !self.rt.schedule.enabled() && matches!(class, TxClass::Hold | TxClass::Motion) {
                self.rt.legacy_goal_proof[axis] = LegacyGoalProof::AwaitingReadback { deadline: at + TORQUE_FRESH };
            }
            let repeated_rest_hold = proven && class == TxClass::Hold
                && self.rt.last_goal_steps[axis] == Some(raw)
                && self.cached_raw_steps[axis] == i32::from(raw)
                && self.last_feedback_instant[axis].is_some_and(|sample| {
                    at.saturating_duration_since(sample) < STOPPED_DISABLE_FEEDBACK_MAX_AGE
                });
            self.rt.last_goal_steps[axis] = proven.then_some(raw);
            if !repeated_rest_hold {
                self.last_motion_write_at[axis] = Some(at);
                self.rest_pose_window[axis].reset();
            }
        }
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
        if self.rt.schedule.enabled() {
            return self.rt_scheduled_output(requested, targets, hold);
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
                    && self.rt.legacy_goal_proof[axis] == LegacyGoalProof::Ready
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
        } else if self.rt.schedule.enabled() && self.torque_enable_commanded && !self.rt.pending() {
            self.rt_scheduled_ancillary();
            self.rt_expire_authority();
            !self.line.has_exchange() && !self.line.is_quarantined()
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
        TxRefusal::ByteCeilingExceeded { .. } => Err(ArmDriverError::ProtocolStatic(
            "FEETECH_EXCHANGE_BYTE_CEILING",
        )),
        TxRefusal::InvalidShape(code) => Err(ArmDriverError::ProtocolStatic(code)),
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
            worst_unit_time: if self.rt.schedule.enabled() { super::schedule::READ_WINDOW } else { UNIT },
            axis_watchdog: None,
            stall_limit: STALL,
            evidence_reads_required: 2,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, mut io: ReleaseIo) {
        self.rt_set_mode(true);
        self.rt_expire_authority();
        self.line.set_echo_mode(EchoMode::from_option(self.tx_echo));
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
        self.rt_check_scheduled_disable_scope()?;
        if let Some(ctx) = self.rt.transition
            .filter(|job| !matches!(job.phase, Phase::ScheduledRest))
            .and_then(|job| job.requested_ctx)
        {
            self.rt.disable_keys.validate_active_scope(ctx)?;
            self.rt_check_disable_or_retire(ctx)?;
        }
        self.rt_finalize();
        if self.rt.schedule.enabled() && self.rt.transition.is_none()
            && self.torque_enable_commanded && self.relock_mask == 0
        {
            return self.rt_scheduled_background();
        }
        if !self.rt_pump(true)? || self.line.has_exchange() {
            return Ok(());
        }
        self.rt_finalize();
        if let Some(job) = self.rt.transition {
            match job.phase {
                Phase::ScheduledRest => return Ok(()),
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
                    if self.rt.schedule.enabled() {
                        let mut fence = job.fence;
                        fence.authority_deadline = Some(fence.authority_deadline.map_or(job.expires, |at| at.min(job.expires)));
                        self.rt_scheduled_verify(job.mask, fence, job.park)?;
                        self.rt_finalize();
                        return Ok(());
                    }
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
        if self.rt.schedule.enabled() {
            self.rt_scheduled_background()
        } else {
            self.rt_background()
        }
    }

    fn read_executor_step2_feedback(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
    ) -> Option<Result<(u16, bool), ArmDriverError>> {
        Some(self.rt_receive_until(out, deadline, MAX_RX))
    }

    fn supports_feetech_release_schedule(&self) -> bool {
        true
    }

    fn set_release_schedule(&mut self, schedule: Option<ReleaseSchedule>) {
        if schedule.is_some() && !self.rt.schedule.enabled() {
            self.line.set_hold_owed(false);
            self.rt_seed_ancillary_ages();
        }
        self.rt.schedule.stage(schedule);
        self.rt_expire_authority();
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.rt.schedule.stage(None);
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
    fn supports_position_inhibits(&self) -> bool { true }
    fn position_inhibit_mask(&self) -> u64 {
        let mask = self.rt.authority.inhibit_mask();
        #[cfg(test)]
        let mask = mask | self.rt.recovery_test_inhibit_mask;
        mask
    }

    fn position_inhibits_into(&self, out: &mut [Option<AxisPositionInhibit>]) -> usize {
        self.rt.authority.inhibits(&self.motor_status, out)
    }

    fn isolated_axis_mask(&self) -> u64 {
        self.rt.authority.isolation_mask()
    }

    fn isolated_axes_into(&self, out: &mut [Option<AxisIsolationState>]) -> usize {
        self.rt.authority.isolations(&self.servo_ids, out)
    }

    fn rt_admission_metrics(&self) -> Option<RtAdmissionMetrics> {
        self.rt.schedule.enabled().then(|| self.rt.authority.metrics())
    }

    fn position_status_into(&self, out: &mut [u8]) -> usize {
        let n = out.len().min(self.motor_status.len());
        out[..n].copy_from_slice(&self.motor_status[..n]);
        n
    }

    fn begin_recovery_preseed(
        &mut self,
        authorization: RecoveryPreseedAuthorization,
    ) -> Option<Result<TorqueProgress, ArmDriverError>> {
        Some(self.rt_start_torque_inner(None, None, Some(authorization)))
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
                axis: report.joint_status[..report.dof].iter()
                    .position(|&status| status == JointHoldStatus::UnheldTxFailed)
                    .or_else(|| report.joint_status[..report.dof].iter().position(|&status| status == JointHoldStatus::Queued))
                    .map_or(unsent.trailing_zeros() as u8, |axis| axis as u8),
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
        self.rt.disable_authority = Some((deadline, lease));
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

#[cfg(test)]
mod recovery_tests;
