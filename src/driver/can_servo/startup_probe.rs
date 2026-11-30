//! Read-only startup survey using the Damiao status decoder and RX fence.

use std::time::{Duration, Instant};

use crate::driver::rt_contract::{
    AxisProbe, ProbeFailure, ProbeReport, TorqueEvidence, TorqueReg, VerifiedMode,
};
use crate::driver::{
    ArmDriver, Deadline, DAMIAO_FEEDBACK_VALID_WINDOW, SHUTDOWN_DISARM_PROOF_WINDOW,
};
use crate::protocol::damiao;
use crate::transport::{CanTransport, TransportError};

use super::startup_hold::{HoldFence, HoldTx};
use super::{ContinuityBypass, DamiaoArmDriver, DamiaoControlMode, TxKind, TxRefusal, MAX_MODE_JOINTS};

type QueryMark = (u64, Instant);
const RX_BATCH: usize = 64;

#[derive(Clone, Copy)]
struct SurveyMark {
    query: QueryMark,
    witness: Option<HoldTx>,
}

pub(super) fn fresh_reply(
    mark: QueryMark,
    seq: u64,
    at: Instant,
    now: Instant,
    max_age: Duration,
) -> bool {
    seq > mark.0 && at >= mark.1 && now.saturating_duration_since(at) <= max_age
}

#[derive(Default)]
pub(super) struct StartupProbeState {
    survey: Option<Survey>,
    pending_status: [Option<PendingStatus>; MAX_MODE_JOINTS],
    attempts: u16,
    pub(super) readback_modes: [Option<(DamiaoControlMode, Instant)>; MAX_MODE_JOINTS],
    epoch: [Option<QueryMark>; MAX_MODE_JOINTS],
    pub(super) hold_on_mask: u64,
}

#[derive(Clone, Copy)]
struct PendingStatus {
    mark: QueryMark,
    overlapped: bool,
}

impl StartupProbeState {
    pub(super) fn is_active(&self) -> bool {
        self.survey.is_some()
    }
}

struct Survey {
    deadline: Instant,
    wall_deadline: Instant,
    dispatched: bool,
    drained: bool,
    axis_rx: bool,
    status_tx_failed: bool,
    marks: [Option<SurveyMark>; MAX_MODE_JOINTS],
    answers: [AxisProbe; MAX_MODE_JOINTS],
    report: ProbeReport,
}

impl<C: CanTransport> DamiaoArmDriver<C> {
    pub(super) fn startup_status_pending(&self, axis: usize) -> bool {
        self.startup_probe.pending_status[axis].is_some_and(|pending| {
            self.since(pending.mark.1) < SHUTDOWN_DISARM_PROOF_WINDOW
        })
    }

    pub(super) fn note_startup_axis_rx(&mut self) {
        if let Some(survey) = self.startup_probe.survey.as_mut() {
            survey.axis_rx = true;
        }
    }

    pub(super) fn record_status_query_attempt(
        &mut self,
        motor: u16,
        mark: QueryMark,
        may_deliver: bool,
    ) {
        self.startup_probe.attempts = self.startup_probe.attempts.wrapping_add(1);
        if !may_deliver {
            return;
        }
        let Some(axis) = self.motor_ids.iter().position(|&id| id == motor) else {
            return;
        };
        if let Some(slot) = self.startup_probe.pending_status.get_mut(axis) {
            let overlapped = slot.is_some_and(|pending| {
                mark.1.saturating_duration_since(pending.mark.1) < SHUTDOWN_DISARM_PROOF_WINDOW
            });
            *slot = Some(PendingStatus { mark, overlapped });
            self.invalidate_startup_query(axis);
        }
    }

    pub(super) fn invalidate_startup_query(&mut self, axis: usize) {
        if let Some(survey) = self.startup_probe.survey.as_mut() {
            if survey.marks[axis].take().is_some() {
                survey.answers[axis] = AxisProbe::Unknown;
                survey.report.failure = Some(ProbeFailure::Incomplete);
            }
        }
    }

    pub(super) fn observe_startup_status(
        &mut self,
        axis: usize,
        at: Instant,
        now: Instant,
        decode_offset_ns: Option<i128>,
        status: u8,
        position: f32,
    ) {
        let Some(pending) = self.startup_probe.pending_status.get_mut(axis) else {
            return;
        };
        if pending.is_some_and(|pending| {
            !pending.overlapped
                && fresh_reply(
                    pending.mark,
                    self.rx_seq,
                    at,
                    now,
                    SHUTDOWN_DISARM_PROOF_WINDOW,
                )
        }) {
            *pending = None;
        }
        let Some(survey) = self.startup_probe.survey.as_mut() else {
            return;
        };
        let Some(mark) = survey.marks[axis].as_mut() else {
            return;
        };
        if self.awaiting_rx_boundary
            || now >= survey.deadline
            || at >= survey.deadline
            || Instant::now() >= survey.wall_deadline
            || !fresh_reply(mark.query, self.rx_seq, at, now, DAMIAO_FEEDBACK_VALID_WINDOW)
        {
            return;
        }
        let torque = startup_torque(status);
        if let Some(witness) = &mut mark.witness {
            witness.observe(self.rx_seq, at, decode_offset_ns, status);
        }
        // Preserve affirmative On observed anywhere in the survey. An adverse
        // reply must not hide the other axes, or be erased by later Off.
        let replace = match survey.answers[axis] {
            AxisProbe::Answered {
                torque: TorqueReg::On,
                ..
            } => false,
            AxisProbe::Answered {
                torque: TorqueReg::Unknown,
                ..
            } => torque != TorqueReg::Off,
            _ => true,
        };
        if replace {
            survey.answers[axis] = AxisProbe::Answered {
                torque,
                fault: (status >= 0x8).then_some(status),
                mode: self.startup_probe.readback_modes[axis]
                    .map(|(mode, verified_at)| VerifiedMode {
                        value: Self::mode_value(mode) as u8,
                        verified_at,
                    }),
                position_fresh: position.is_finite(),
                at,
            };
        }
    }

    pub(super) fn startup_torque_observation(&self, axis: usize) -> TorqueEvidence {
        let unknown = TorqueEvidence::UNKNOWN;
        let Some(mark) = self.startup_probe.epoch.get(axis).copied().flatten() else {
            return unknown;
        };
        let Some(at) = self.last_feedback_instant[axis] else {
            return unknown;
        };
        let seq = self.last_feedback_seq[axis];
        if self.awaiting_rx_boundary
            || self.last_nondisarm_evidence_seq[axis] > seq
            || !fresh_reply(mark, seq, at, self.now(), DAMIAO_FEEDBACK_VALID_WINDOW)
        {
            return unknown;
        }
        let state = startup_torque(self.motor_status[axis]);
        if state == TorqueReg::Unknown {
            return unknown;
        }
        TorqueEvidence {
            state,
            request_seq: seq,
            last_torque_tx_seq: 0,
            at: Some(at),
            reads: 1,
        }
    }

    pub(super) fn run_startup_survey(
        &mut self,
        wall_deadline: Instant,
        out: &mut [AxisProbe],
    ) -> ProbeReport {
        out.fill(AxisProbe::Silent);
        self.startup_probe.hold_on_mask = 0;
        if self.in_active_control_release() || self.tx_release_deadline.is_some() {
            return failed_probe(ProbeFailure::Incomplete);
        }
        let wall_now = Instant::now();
        let budget = wall_deadline
            .saturating_duration_since(wall_now)
            .min(SHUTDOWN_DISARM_PROOF_WINDOW);
        let wall_deadline = wall_now + budget;
        let deadline = self.now() + budget;
        if let Err(failure) = self.begin_startup_survey(deadline, wall_deadline, out.len()) {
            return failed_probe(failure);
        }
        loop {
            if let Some(report) = self.poll_startup_survey(out) {
                return report;
            }
            let remaining = deadline
                .saturating_duration_since(self.now())
                .min(wall_deadline.saturating_duration_since(Instant::now()));
            self.pause(remaining.min(Duration::from_millis(1)));
        }
    }

    fn begin_startup_survey(
        &mut self,
        deadline: Instant,
        wall_deadline: Instant,
        out_len: usize,
    ) -> Result<(), ProbeFailure> {
        let n = self.motor_ids.len();
        if self.startup_probe.survey.is_some()
            || n == 0
            || n > MAX_MODE_JOINTS
            || out_len < n
            || self.disarm_probe_active
            || self.is_enabled
            || self.is_enabling
            || self.torque_transition_pending()
            || self.disable_dispatched_mask != 0
            || self.panic_disable_active
            || !self.poll_tx_allowed()
            || !self.can.supports_nonblocking_rt()
            || !(self.can.flush_is_noop() || self.can.supports_bounded_flush())
            || self.total_pending_tx_len() != 0
        {
            return Err(ProbeFailure::Incomplete);
        }
        if self.now() >= deadline || Instant::now() >= wall_deadline {
            return Err(ProbeFailure::Deadline);
        }
        self.startup_probe.epoch.fill(None);
        self.startup_probe.survey = Some(Survey {
            deadline,
            wall_deadline,
            dispatched: false,
            drained: false,
            axis_rx: false,
            status_tx_failed: false,
            marks: [None; MAX_MODE_JOINTS],
            answers: [AxisProbe::Silent; MAX_MODE_JOINTS],
            report: ProbeReport::PASSIVE,
        });
        Ok(())
    }

    fn poll_startup_survey(&mut self, out: &mut [AxisProbe]) -> Option<ProbeReport> {
        let survey = self
            .startup_probe
            .survey
            .as_ref()
            .expect("active startup survey");
        let deadline = survey.deadline;
        let wall_deadline = survey.wall_deadline;
        if out.len() < self.motor_ids.len()
            || !self.poll_tx_allowed()
            || self.torque_transition_pending()
        {
            return Some(self.finish_startup_survey(out, Some(ProbeFailure::Incomplete)));
        }
        if self.now() < deadline && Instant::now() < wall_deadline {
            if !survey.dispatched {
                if let Some(failure) = self.dispatch_startup_queries(deadline) {
                    return Some(self.finish_startup_survey(out, Some(failure)));
                }
            }
            let (rx, drained) = self.drain_startup_survey_rx(deadline);
            let survey = self
                .startup_probe
                .survey
                .as_mut()
                .expect("active startup survey");
            survey.report.rx = survey.report.rx.saturating_add(rx);
            match drained {
                Err(_) => {
                    return Some(self.finish_startup_survey(out, Some(ProbeFailure::Transport)))
                }
                Ok(drained) => {
                    survey.drained = drained;
                    if drained
                        && survey.dispatched
                        && (!survey.status_tx_failed || survey.axis_rx)
                        && survey.answers[..self.motor_ids.len()]
                            .iter()
                            .all(|a| *a != AxisProbe::Silent)
                    {
                        return Some(self.finish_startup_survey(out, None));
                    }
                }
            }
        }
        if self.now() >= deadline || Instant::now() >= wall_deadline {
            let survey = self
                .startup_probe
                .survey
                .as_ref()
                .expect("active startup survey");
            // Waiting out the query window is the expected result for a silent axis.
            let failure = (!survey.dispatched || !survey.drained).then_some(ProbeFailure::Deadline);
            return Some(self.finish_startup_survey(out, failure));
        }
        None
    }

    fn drain_startup_survey_rx(
        &mut self,
        deadline: Instant,
    ) -> (u16, Result<bool, TransportError>) {
        let drain = || self.drain_rx_frames_only_counted(Some(Deadline { at: deadline }), RX_BATCH);
        #[cfg(target_os = "linux")]
        {
            crate::transport::socketcan::with_bounded_receive(drain)
        }
        #[cfg(not(target_os = "linux"))]
        {
            let mut drain = drain;
            drain()
        }
    }

    fn dispatch_startup_queries(&mut self, limit: Instant) -> Option<ProbeFailure> {
        // Require an empty read before recording query marks without arming
        // the torque-transition RX boundary.
        let (rx, drain) = self.drain_startup_survey_rx(limit);
        let survey = self
            .startup_probe
            .survey
            .as_mut()
            .expect("active startup survey");
        survey.report.rx = survey.report.rx.saturating_add(rx);
        match drain {
            Ok(true) => {}
            Ok(false) => return None,
            Err(_) => return Some(ProbeFailure::Transport),
        }
        let mut marks = [None; MAX_MODE_JOINTS];
        let attempts = self.startup_probe.attempts;
        let mut failure = None;
        let mut status_tx_failed = false;
        for (i, mark) in marks.iter_mut().enumerate().take(self.motor_ids.len()) {
            if self.rt_torque_tx_seq[i].is_some()
                || self.startup_status_pending(i)
            {
                failure = Some(ProbeFailure::Incomplete);
                continue;
            }
            let id = self.motor_ids[i];
            match self.send(
                TxKind::DisableProbe,
                None,
                Some(Deadline { at: limit }),
                false,
                ContinuityBypass::None,
                None,
                &mut None,
                |_| Some(damiao::build_refresh_frame(id)),
            ) {
                Ok((_, seq, at, offset_ns)) => {
                    let witness = self.can.flush_is_noop().then(|| {
                        HoldTx::new(seq, HoldFence { at, offset_ns })
                    });
                    *mark = Some(SurveyMark { query: (seq, at), witness });
                }
                Err(TxRefusal::DeadlinePassed) => {
                    failure = Some(ProbeFailure::Deadline);
                    break;
                }
                Err(TxRefusal::Transport(_)) => status_tx_failed = true,
                Err(_) => failure = Some(ProbeFailure::Incomplete),
            }
        }
        let tx = self.startup_probe.attempts.wrapping_sub(attempts);
        let survey = self
            .startup_probe
            .survey
            .as_mut()
            .expect("active startup survey");
        survey.report.tx = tx;
        survey.report.queried = tx != 0;
        survey.report.failure = failure;
        survey.status_tx_failed = status_tx_failed;
        for (answer, mark) in survey.answers.iter_mut().zip(&marks).take(self.motor_ids.len()) {
            if mark.is_none() {
                *answer = AxisProbe::Unknown;
            }
        }
        if marks.iter().any(Option::is_some) {
            if !self.can.flush_is_noop() && self.now() >= limit {
                return Some(ProbeFailure::Deadline);
            }
            if self.can.flush().is_err() {
                return Some(ProbeFailure::Transport);
            }
        }
        let survey = self
            .startup_probe
            .survey
            .as_mut()
            .expect("active startup survey");
        survey.marks = marks;
        survey.dispatched = true;
        None
    }

    fn finish_startup_survey(
        &mut self,
        out: &mut [AxisProbe],
        failure: Option<ProbeFailure>,
    ) -> ProbeReport {
        let survey = self
            .startup_probe
            .survey
            .take()
            .expect("active startup survey");
        self.startup_probe.hold_on_mask = survey.marks.iter().enumerate()
            .filter(|(_, mark)| mark.and_then(|mark| mark.witness).and_then(|witness| witness.on_at()).is_some())
            .fold(0, |mask, (axis, _)| mask | (1 << axis));
        let count = self.motor_ids.len().min(out.len());
        out[..count].copy_from_slice(&survey.answers[..count]);
        let mut report = survey.report;
        report.failure = failure.or(report.failure);
        if count < self.motor_ids.len() {
            report.failure = Some(ProbeFailure::Incomplete);
        }
        if survey.status_tx_failed && report.failure.is_none() {
            if survey.axis_rx {
                report.failure = Some(ProbeFailure::Transport);
            } else {
                // A drained survey with only submission errors and no axis
                // traffic is the unpowered-bus case.
                out[..count].fill(AxisProbe::Silent);
            }
        }
        report.complete = report.failure.is_none();
        for answer in &mut out[..count] {
            if let AxisProbe::Answered {
                at, position_fresh, ..
            } = answer
            {
                *position_fresh &= self.since(*at) <= DAMIAO_FEEDBACK_VALID_WINDOW;
            }
        }
        if report.complete {
            for (axis, answer) in out.iter().enumerate().take(count) {
                if *answer == AxisProbe::Silent {
                    // Silence breaks continuity with the earlier mode readback.
                    self.startup_probe.readback_modes[axis] = None;
                }
                if matches!(
                    answer,
                    AxisProbe::Answered {
                        torque: TorqueReg::On | TorqueReg::Off,
                        ..
                    }
                ) {
                    self.startup_probe.epoch[axis] = survey.marks[axis].map(|mark| mark.query);
                }
            }
            let all_off = out[..count].iter().enumerate().all(|(axis, answer)| {
                matches!(
                    answer,
                    AxisProbe::Answered {
                        torque: TorqueReg::Off,
                        ..
                    }
                ) && self.startup_torque_observation(axis).state == TorqueReg::Off
            });
            self.motor_disarmed_after_enable.fill(all_off);
        }
        report
    }
}

fn startup_torque(status: u8) -> TorqueReg {
    match status {
        0 => TorqueReg::Off,
        1 => TorqueReg::On,
        _ => TorqueReg::Unknown,
    }
}

fn failed_probe(failure: ProbeFailure) -> ProbeReport {
    ProbeReport {
        complete: false,
        failure: Some(failure),
        ..ProbeReport::PASSIVE
    }
}

#[cfg(test)]
#[path = "startup_probe_tests.rs"]
mod tests;
