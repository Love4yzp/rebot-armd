//! Reconcile the Damiao RAM TIMEOUT register before handing the driver to a control owner.

use std::time::{Duration, Instant};

use crate::driver::can_servo::{ContinuityBypass, DamiaoArmDriver, StopStamp, TxKind, TxRefusal};
use crate::driver::{
    ArmDriver, ArmDriverError, CommissioningExt, Deadline,
    StartupTimeoutOutcome, StartupTimeoutSubmission,
};
use crate::protocol::damiao;
use crate::transport::{CanTransport, TransportError, MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS};

use super::engine::recovery::can_rx_time_to_monotonic;
use super::registers::REGISTER_REPLY_TIMEOUT;

const ROUND_TIMEOUT: Duration = Duration::from_millis(20);
const ROUND_PAUSE: Duration = Duration::from_millis(10);
const RX_PAUSE: Duration = Duration::from_micros(500);

#[derive(Clone, Copy)]
struct ReplyWindow {
    seq: u64,
    start: Instant,
    offset_ns: Option<i128>,
}

enum StartupWriteError {
    BeforeSend(ArmDriverError),
    DeliveryUncertain(TransportError),
}

impl From<ArmDriverError> for StartupWriteError {
    fn from(error: ArmDriverError) -> Self {
        Self::BeforeSend(error)
    }
}

impl<C: CanTransport> DamiaoArmDriver<C> {
    fn drain_startup_rx(&mut self) -> Result<(), ArmDriverError> {
        for _ in 0..8 {
            if self.drain_rx_only_record_registers()? {
                return Ok(());
            }
        }
        Err(ArmDriverError::ProtocolStatic("startup TIMEOUT RX queue did not drain"))
    }

    fn clear_startup_reply_log(&mut self) {
        self.commissioning_clear_register_log();
        self.register_replies.clear();
        self.register_reply_log.clear();
    }

    /// Report a single usable reply as an observation. Damiao replies carry no request ID.
    fn startup_timeout_observation(
        &self,
        id: u16,
        reply_id: u32,
        write: bool,
        window: ReplyWindow,
    ) -> Option<u32> {
        if self.comm_reg_reply_overflow {
            return None;
        }
        let mut value = None;
        for reply in self.comm_reg_replies[..self.comm_reg_reply_len].iter().flatten() {
            if reply.motor_id != id || reply.rid != damiao::RID_TIMEOUT || reply.write != write {
                continue;
            }
            let same_clock = match (window.offset_ns, reply.decode_offset_ns) {
                (Some(tx), Some(rx)) => (tx - rx).abs() <= MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS,
                (None, None) => true,
                _ => false,
            };
            if value.is_some()
                || !same_clock
                || reply.reply_id != reply_id
                || reply.rx_seq <= window.seq
                || reply.rx_at < window.start
                || reply.rx_at >= window.start + REGISTER_REPLY_TIMEOUT
            {
                return None;
            }
            value = Some(u32::from_le_bytes(reply.value));
        }
        value
    }

    fn finish_startup_exchange(
        &mut self,
        id: u16,
        reply_id: u32,
        write: bool,
        window: ReplyWindow,
        stamp: StopStamp,
    ) -> Result<Option<u32>, ArmDriverError> {
        self.flush_can_and_commit()?;
        let deadline = window.start + REGISTER_REPLY_TIMEOUT;
        let mut usable = true;
        loop {
            self.strict_stop_check(Some(stamp))?;
            let drained = self.drain_register_rx(|driver, frame, rx_time| {
                if frame.id != 0x7FF
                    && damiao::parse_register_reply(frame).is_some_and(|reply| {
                        reply.motor_id == id && reply.rid == damiao::RID_TIMEOUT && reply.write == write
                    })
                    && (driver.awaiting_rx_boundary
                        || rx_time.is_none_or(|time| {
                            can_rx_time_to_monotonic(&driver.can, time, driver.now()).is_err()
                        }))
                {
                    usable = false;
                }
                Ok(())
            })?;
            if self.now() >= deadline {
                return Ok(if usable && drained {
                    self.startup_timeout_observation(id, reply_id, write, window)
                } else {
                    None
                });
            }
            self.pause(RX_PAUSE);
        }
    }

    fn read_startup_timeout(
        &mut self,
        id: u16,
        reply_id: u32,
        stamp: StopStamp,
    ) -> Result<Option<u32>, ArmDriverError> {
        self.drain_startup_rx()?;
        self.clear_startup_reply_log();
        self.ensure_release_tx_tick();
        let (_, seq, start, offset_ns) = self.send(
            TxKind::Refresh,
            Some(stamp),
            None,
            false,
            ContinuityBypass::None,
            None,
            &mut None,
            |_| Some(damiao::build_read_register_frame(id, damiao::RID_TIMEOUT)),
        ).map_err(Self::refusal_to_driver_err)?;
        self.finish_startup_exchange(id, reply_id, false, ReplyWindow { seq, start, offset_ns }, stamp)
    }

    fn check_startup_disarm_evidence(&self, gate_seq: u64) -> Result<(), ArmDriverError> {
        if self.awaiting_rx_boundary {
            return Err(ArmDriverError::ProtocolStatic(
                "startup TIMEOUT disarm evidence lost RX continuity",
            ));
        }
        if let Some(k) = self.last_nondisarm_evidence_seq.iter().position(|&seq| seq > gate_seq) {
            let motor = self.motor_ids[k];
            return Err(ArmDriverError::Protocol(format!(
                "startup TIMEOUT disarm evidence contains adverse or untrustworthy feedback from J{} (CAN ID 0x{motor:X})",
                k + 1
            )));
        }
        Ok(())
    }

    fn gather_startup_round(
        &mut self,
        round: usize,
        gate_seq: u64,
        stamp: StopStamp,
    ) -> Result<Instant, ArmDriverError> {
        self.check_startup_disarm_evidence(gate_seq)?;
        self.drain_startup_rx()?;
        self.check_startup_disarm_evidence(gate_seq)?;
        self.control_release_id = self.control_release_id.wrapping_add(1).max(1);
        self.ensure_release_tx_tick();
        let round_seq = self.rx_seq;
        let round_start = self.now();
        let deadline = Deadline::after(round_start, ROUND_TIMEOUT);
        let fresh = |driver: &Self, k: usize| {
            driver.last_feedback_instant[k].filter(|&at| {
                driver.last_feedback_seq[k] > round_seq
                    && driver.motor_status[k] == 0
                    && at >= round_start
                    && at < deadline.at
            })
        };
        let poll_failure = |driver: &Self, reason: &str| {
            let missing: Vec<_> = driver.motor_ids.iter().enumerate()
                .filter(|&(k, _)| fresh(driver, k).is_none())
                .map(|(k, motor)| format!("J{} (CAN ID 0x{motor:X})", k + 1))
                .collect();
            let detail = if missing.is_empty() {
                "all motors have in-window status-zero evidence".to_owned()
            } else {
                format!("missing fresh status-zero evidence from {}", missing.join(", "))
            };
            ArmDriverError::Protocol(format!(
                "startup TIMEOUT status poll {reason} in round {round}: {detail}"
            ))
        };
        for k in 0..self.motor_ids.len() {
            self.strict_stop_check(Some(stamp))?;
            let motor = self.motor_ids[k];
            match self.send_with_retry(TxKind::Refresh, Some(stamp), Some(deadline), false, |_| {
                Some(damiao::build_refresh_frame(motor))
            }) {
                Ok(_) => {}
                Err(TxRefusal::DeadlinePassed) => {
                    return Err(poll_failure(self, "interrupted by a transmit deadline"));
                }
                Err(error) => return Err(Self::refusal_to_driver_err(error)),
            }
        }
        self.flush_can_and_commit()?;
        while !deadline.passed(self.now()) {
            self.strict_stop_check(Some(stamp))?;
            self.drain_startup_rx()?;
            self.check_startup_disarm_evidence(gate_seq)?;
            let oldest = (0..self.motor_ids.len()).map(|k| fresh(self, k)).min().flatten();
            if let Some(oldest) = oldest.filter(|_| !deadline.passed(self.now())) {
                return Ok(oldest);
            }
            self.pause(RX_PAUSE);
        }
        Err(poll_failure(self, "expired"))
    }

    fn gather_startup_write_evidence(&mut self, stamp: StopStamp) -> Result<(u64, Instant), ArmDriverError> {
        self.drain_startup_rx()?;
        let gate_seq = self.rx_seq;
        self.whole_arm_rest_window.reset();
        self.gather_startup_round(1, gate_seq, stamp)?;
        self.pause(ROUND_PAUSE);
        self.gather_startup_round(2, gate_seq, stamp)?;
        self.pause(ROUND_PAUSE);
        let oldest_round_three = self.gather_startup_round(3, gate_seq, stamp)?;
        Ok((gate_seq, oldest_round_three))
    }

    fn send_startup_timeout_write(
        &mut self,
        id: u16,
        counts: u32,
        stamp: StopStamp,
        estop_ok: &mut dyn FnMut() -> Result<(), ArmDriverError>,
    ) -> Result<ReplyWindow, StartupWriteError> {
        for attempt in 0..=3 {
            self.strict_stop_check(Some(stamp))?;
            estop_ok()?;
            let (gate_seq, oldest_round_three) = self.gather_startup_write_evidence(stamp)?;
            estop_ok()?;
            self.strict_stop_check(Some(stamp))?;
            // The write needs fresh disarm proof only: TIMEOUT is a RAM register of a disabled
            // motor, so the arm's pose does not matter (B601-DM 2026-12-02: J4 0.105 rad off rest
            // blocked the restore and every Enable until armd restarted).
            let max_age = self
                .rest_envelope
                .map_or(crate::driver::ZERO_FEEDBACK_MAX_AGE, |envelope| envelope.feedback_max_age);
            let deadline = Deadline::after(oldest_round_three, max_age);
            self.clear_startup_reply_log();
            self.ensure_release_tx_tick();
            let mut gate_error = None;
            let sent = self.send(
                TxKind::ModeWrite,
                Some(stamp),
                Some(deadline),
                false,
                ContinuityBypass::None,
                Some(&mut |driver| {
                    let check = (|| {
                        driver.check_startup_disarm_evidence(gate_seq)?;
                        driver.drain_startup_rx()?;
                        driver.check_startup_disarm_evidence(gate_seq)?;
                        if !driver.is_hardware_disarmed_confirmed() {
                            return Err(ArmDriverError::ProtocolStatic(
                                "startup TIMEOUT write requires fresh confirmed disarm of every motor",
                            ));
                        }
                        estop_ok()?;
                        driver.strict_stop_check(Some(stamp))
                    })();
                    check.map_err(|error| {
                        gate_error = Some(error);
                        "startup TIMEOUT gate refused"
                    })
                }),
                &mut None,
                |_| Some(damiao::build_write_register_u32_frame(id, damiao::RID_TIMEOUT, counts)),
            );
            match sent {
                Ok((_, seq, start, offset_ns)) => return Ok(ReplyWindow { seq, start, offset_ns }),
                Err(TxRefusal::Transport(e))
                    if e.is_tx_backpressure() && !self.rt_no_sleep && attempt < 3 =>
                {
                    self.pause(Duration::from_micros(100));
                }
                Err(TxRefusal::Transport(error)) if !error.is_tx_backpressure() => {
                    return Err(StartupWriteError::DeliveryUncertain(error));
                }
                Err(r) => {
                    return Err(gate_error.unwrap_or_else(|| Self::refusal_to_driver_err(r)).into());
                }
            }
        }
        unreachable!("the final attempt returns a result")
    }

    pub(super) fn reconcile_startup_timeout_impl(
        &mut self,
        joint: usize,
        counts: u32,
        estop_ok: &mut dyn FnMut() -> Result<(), ArmDriverError>,
    ) -> Result<StartupTimeoutOutcome, ArmDriverError> {
        let Some(&id) = self.motor_ids.get(joint) else {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: joint + 1,
            });
        };
        if !(1..=crate::mit::MAX_TIMEOUT_COUNTS).contains(&counts)
            || self.is_enabled || self.is_enabling
        {
            return Err(ArmDriverError::ProtocolStatic(
                "startup TIMEOUT restore needs valid counts and torque off",
            ));
        }
        let stamp = self.current_stop_stamp();
        self.strict_stop_check(Some(stamp))?;
        estop_ok()?;
        let ids = self.read_registers_fresh(joint, &[damiao::RID_ESC_ID, damiao::RID_MST_ID], stamp, false)?;
        let reply_id = ids[1].1;
        if u32::from_le_bytes(ids[0].0) != u32::from(id)
            || ids[0].1 != reply_id || u32::from_le_bytes(ids[1].0) != reply_id
            || !self.valid_register_reply_id(joint, reply_id)
        {
            return Err(ArmDriverError::ProtocolStatic("startup TIMEOUT motor identity mismatch"));
        }
        let before = self.read_startup_timeout(id, reply_id, stamp)?;
        if before == Some(counts) {
            return Ok(StartupTimeoutOutcome::AlreadyMatches);
        }

        let window = match self.send_startup_timeout_write(id, counts, stamp, estop_ok) {
            Ok(window) => window,
            Err(StartupWriteError::BeforeSend(error)) => return Err(error),
            Err(StartupWriteError::DeliveryUncertain(error)) => {
                return Ok(StartupTimeoutOutcome::DeliveryUncertain {
                    motor_id: id,
                    error: error.into(),
                });
            }
        };
        let mut submission = StartupTimeoutSubmission {
            motor_id: id,
            before,
            ack: None,
            readback: None,
            interrupted: None,
        };
        let observations = (|| {
            submission.ack = self.finish_startup_exchange(id, reply_id, true, window, stamp)?;
            estop_ok()?;
            submission.readback = self.read_startup_timeout(id, reply_id, stamp)?;
            Ok(())
        })();
        submission.interrupted = observations.err();
        Ok(StartupTimeoutOutcome::Written(submission))
    }
}
