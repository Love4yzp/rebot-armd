use super::{DISABLE_CONFIRM_TIMEOUT, KEEPALIVE, SendGate, SimArmDriver, require_torque_send, send_nonblocking};
use crate::driver::handshake::Deadline;
use crate::driver::rt_contract::{
    AxisProbe, ExemptTxBound, ExemptTxClass, IoUnit, ProbeReport, ReleaseIo, ReleaseIoUsed,
    RtDriverExt, RtIoBounds, StopOutput, TorqueEvidence, TorqueReg,
};
use crate::driver::{ArmDriver, ArmDriverError, JointTarget, TorqueOutcome, TorqueProgress};
use crate::rt_core::mailbox::MAX_DOF;
use crate::torque::MotorWriteOutcome;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

const STALL_LIMIT: Duration = Duration::from_millis(45);
const MAX_TX: u16 = 3;

#[derive(Clone, Copy)]
pub(super) enum FeedbackPoll {
    Budgeted(Instant),
    ExecutorStep2(Instant),
    TorqueTransition,
}

pub(super) struct Release {
    tx_cutoff: Instant,
    requested_disable: bool,
    protective_disable: bool,
    stop_called: bool,
}

pub(super) fn axis_mask(dof: usize) -> u64 {
    (1u64 << dof.min(MAX_DOF)) - 1
}

impl SimArmDriver {
    /// Sole owner-side UDP send boundary. The RX thread has its own writer permit.
    pub(super) fn submit_owner_datagram(
        &mut self,
        gate: SendGate,
        poll: Option<FeedbackPoll>,
        release_estop: Option<&crate::rt_core::urgent::SafeHoldReleasePermit<'_>>,
    ) -> Result<MotorWriteOutcome, ArmDriverError> {
        if (self.writer.is_rt() || self.release.is_some()) && !self.writer.owner_ready() {
            return Err(ArmDriverError::TxDeferred { pending: 1 });
        }

        // Keep the coherent RX sample current through the non-blocking UDP submission.
        let _requested_rx = if let SendGate::DisableRequested { started_at } = gate {
            let rx = if self.writer.is_rt() {
                self.shared.try_lock()
            } else {
                self.shared.lock().map_err(std::sync::TryLockError::Poisoned)
            }.map_err(|_| ArmDriverError::TorqueOffWouldDrop)?;
            self.check_stopped_disable_requested(&rx, started_at)?;
            Some(rx)
        } else {
            None
        };
        let sent_at = Instant::now();
        #[cfg(test)]
        let now = self.test_clock.as_ref().map_or(sent_at, |clock| clock.now());
        #[cfg(not(test))]
        let now = sent_at;
        let command = poll.is_none();
        if matches!(
            poll,
            Some(FeedbackPoll::Budgeted(deadline) | FeedbackPoll::ExecutorStep2(deadline))
                if now >= deadline
        ) {
            return Err(ArmDriverError::TxDeferred { pending: 1 });
        }
        let apply_cutoff = !matches!(poll, Some(FeedbackPoll::ExecutorStep2(_)));
        let staged_cutoff_expired = apply_cutoff
            && self.tx_release_deadline.is_some_and(|cutoff| now >= cutoff);
        let allowance_exhausted = self.release_tx_allowance_exhausted();
        if let Some(release) = &mut self.release {
            match gate {
                SendGate::DisableRequested { .. }
                    if self.release_tx_limit.is_some() && !release.requested_disable =>
                {
                    release.requested_disable = true;
                }
                SendGate::DisableProtective { .. } if !release.protective_disable => {
                    release.protective_disable = true;
                }
                SendGate::DisableRequested { .. } | SendGate::DisableProtective { .. } => {
                    return Err(ArmDriverError::TxDeferred { pending: 1 });
                }
                SendGate::Target | SendGate::Enable => {
                    // Executor Step 2 feedback may cross the command cutoff,
                    // while still spending an owner TX slot.
                    if allowance_exhausted
                        || staged_cutoff_expired
                        || (apply_cutoff && now >= release.tx_cutoff)
                    {
                        return Err(ArmDriverError::TxDeferred { pending: 1 });
                    }
                    self.release_tx_attempts += 1;
                }
            }
        } else {
            match (gate, poll) {
                (_, Some(FeedbackPoll::ExecutorStep2(_))) if !allowance_exhausted => {
                    // The publication-margin fallback supplies an owner grant
                    // without opening the adapter.
                    self.release_tx_attempts += 1;
                }
                (_, Some(_)) => return Err(ArmDriverError::TxDeferred { pending: 1 }),
                (SendGate::DisableProtective { .. }, None) => {}
                (_, None) if self.writer.is_rt() => {
                    return Err(ArmDriverError::TxDeferred { pending: 1 });
                }
                (SendGate::Target | SendGate::Enable, None) if staged_cutoff_expired => {
                    return Err(ArmDriverError::Transport(
                        crate::transport::TransportError::Timeout,
                    ));
                }
                (_, None) => {}
            }
        }

        let bytes = if command {
            &self.tx_buf
        } else {
            &self.keepalive_bytes
        };
        #[cfg(test)]
        if let Some(hook) = self.at_socket_send_hook.as_ref() {
            hook();
        }
        #[allow(unused_mut)]
        let mut transmit = || {
            #[cfg(any(test, feature = "testing"))]
            let outcome = self.test_next_datagram_outcome.take()
                .unwrap_or_else(|| send_nonblocking(&self.socket, bytes));
            #[cfg(not(any(test, feature = "testing")))]
            let outcome = send_nonblocking(&self.socket, bytes);
            outcome
        };
        let outcome = match release_estop {
            Some(estop) => crate::driver::release_submission::submit(estop, transmit, |outcome| {
                *outcome == MotorWriteOutcome::Deferred
            })?,
            None => transmit(),
        };
        if release_estop.is_some() && outcome != MotorWriteOutcome::Deferred {
            self.safe_hold_release_affected = axis_mask(self.dof);
        }
        #[cfg(feature = "testing")]
        {
            self.test_owner_send_attempts += 1;
        }
        self.last_send_ms.store(
            sent_at.duration_since(self.epoch).as_millis() as u64,
            Ordering::Relaxed,
        );
        Ok(outcome)
    }

    pub(super) fn service_safe_hold_release(
        &mut self,
        estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
        started_at: Instant,
        deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let now = self.clock_now();
        if !estop.release_dispatching() {
            if now >= deadline {
                return Ok(TorqueProgress::Pending { wake: now });
            }
            let gate = SendGate::DisableRequested { started_at };
            let result = self.send_ref(false, false, Some(false), gate, None, Some(estop))
                .and_then(|(_, outcome)| require_torque_send(outcome));
            match result {
                Err(ArmDriverError::TxDeferred { .. }) => {
                    return Ok(TorqueProgress::Pending { wake: now });
                }
                result => result?,
            }
            self.enable_requested = false;
            self.torque_hs = Some((false, Deadline::after(now, DISABLE_CONFIRM_TIMEOUT)));
        }
        let Some((false, confirm)) = self.torque_hs else {
            return Err(ArmDriverError::ProtocolStatic("SAFE-HOLD disable delivery is uncertain"));
        };
        if self.acked(false, confirm) {
            self.torque_hs = None;
            self.modes.fill(crate::driver::JointMode::Position);
            return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        }
        if confirm.passed(now) {
            return Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed));
        }
        Ok(TorqueProgress::Pending { wake: confirm.at })
    }

    fn release_tx_allowance_exhausted(&self) -> bool {
        self.release_tx_limit
            .is_none_or(|limit| self.release_tx_attempts >= limit)
    }

    pub(super) fn maybe_send_keepalive(&mut self, poll: FeedbackPoll) {
        if !self.writer.owner_ready() {
            return;
        }
        let elapsed_ms = self.epoch.elapsed().as_millis() as u64;
        if elapsed_ms.saturating_sub(self.last_send_ms.load(Ordering::Relaxed))
            >= KEEPALIVE.as_millis() as u64
            && matches!(
                self.submit_owner_datagram(SendGate::Target, Some(poll), None),
                Ok(MotorWriteOutcome::Sent)
            )
        {
            self.owner_keepalives_sent += 1;
        }
    }

    fn stop_output(&mut self, requested: u64, sent: u64) -> StopOutput {
        let unsent = requested & !sent;
        let now = Instant::now();
        let mut stalled_axis = None;
        for (axis, since) in self.stop_unsent_since.iter_mut().enumerate() {
            if unsent & (1 << axis) == 0 {
                *since = None;
            } else if now.duration_since(*since.get_or_insert(now)) >= STALL_LIMIT {
                stalled_axis.get_or_insert(axis as u8);
            }
        }
        match stalled_axis {
            Some(axis) => StopOutput::Stalled { axis },
            None if unsent != 0 => StopOutput::Deferred {
                unsent_mask: unsent,
            },
            None => StopOutput::Sent { mask: sent },
        }
    }
}

impl RtDriverExt for SimArmDriver {
    fn metered_release_usage(&self) -> Option<(u16, u16)> {
        Some((0, self.release_tx_attempts))
    }

    fn tighten_release_allowance(&mut self, _rx_remaining: u16, tx_remaining: u16) -> bool {
        let limit = self.release_tx_attempts.saturating_add(tx_remaining).min(MAX_TX);
        self.release_tx_limit = Some(self.release_tx_limit.map_or(limit, |old| old.min(limit)));
        true
    }

    fn rt_io_bounds(&self) -> RtIoBounds {
        let mut exempt_tx = [ExemptTxBound::default(); ExemptTxClass::COUNT];
        for class in [
            ExemptTxClass::RequestedDisable,
            ExemptTxClass::ProtectiveDisable,
        ] {
            exempt_tx[class as usize] = ExemptTxBound {
                max_attempts: 1,
                may_cross_cutoff: true,
            };
        }
        RtIoBounds {
            unit: IoUnit::UdpPacket,
            max_tx_per_release: MAX_TX,
            max_rx_per_release: 0,
            // Provisional owner sizing for one nonblocking local UDP submission.
            worst_unit_time: Duration::from_millis(1),
            axis_watchdog: None,
            stall_limit: STALL_LIMIT,
            evidence_reads_required: 1,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, io: ReleaseIo) {
        self.begin_control_release(io.release_seq);
        self.tighten_release_allowance(io.rx_remaining, io.tx_remaining);
        self.release = Some(Release {
            tx_cutoff: io.tx_cutoff,
            requested_disable: false,
            protective_disable: false,
            stop_called: false,
        });
        self.refresh_from_rx();
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        let release = self.release.take();
        if release.as_ref().is_some_and(|release| !release.stop_called) {
            self.stop_unsent_since.fill(None);
        }
        self.tx_release_deadline = None;
        self.release_tx_limit = None;
        ReleaseIoUsed {
            rx: 0,
            tx: release.map_or(0, |_| self.release_tx_attempts),
            rx_drained: true,
        }
    }

    fn read_executor_step2_feedback(
        &mut self,
        out: &mut Vec<crate::model::JointState>,
        deadline: Instant,
    ) -> Option<Result<(u16, bool), ArmDriverError>> {
        self.maybe_send_keepalive(FeedbackPoll::ExecutorStep2(deadline));
        Some(self.read_joint_states_into(out).map(|()| (0, false)))
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let n = out.len().min(self.dof);
        let evidence = self
            .confirmed_torque()
            .map_or(TorqueEvidence::UNKNOWN, |(state, at)| TorqueEvidence {
                state: if state.enabled {
                    TorqueReg::On
                } else {
                    TorqueReg::Off
                },
                request_seq: state.seq.max(state.enable_seq),
                last_torque_tx_seq: state.enable_seq,
                at: Some(at),
                reads: 1,
            });
        out[..n].fill(evidence);
        n
    }

    fn startup_probe(&mut self, deadline: Instant, out: &mut [AxisProbe]) -> ProbeReport {
        self.sim_startup_probe(deadline, out)
    }

    fn startup_hold_on_mask(&self) -> u64 {
        self.sim_startup_hold_on_mask()
    }

    fn begin_startup_hold_tracking(&mut self) {
        if !self.startup_hold_tracking {
            self.startup_hold_tracking = true;
            for (mode, candidate) in self.modes.iter_mut().zip(self.startup_hold_modes) {
                if let Some(candidate) = candidate {
                    *mode = candidate;
                }
            }
        }
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        if let Some(release) = &mut self.release {
            release.stop_called = true;
        }
        let mask = axis_mask(self.dof);
        if self.torque_hs.is_some() {
            return Ok(self.stop_output(mask, 0));
        }
        let (_, sent) = self.send_measured_hold(mask, hold)?;
        Ok(self.stop_output(mask, sent))
    }
}
