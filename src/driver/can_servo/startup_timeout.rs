//! Exclusive TIMEOUT exchanges used before the startup driver is handed to an owner.

use std::time::{Duration, Instant};

use crate::driver::can_servo::{ContinuityBypass, DamiaoArmDriver, StopStamp, TxKind, TxRefusal};
use crate::driver::{ArmDriver, ArmDriverError, RestPoseGateStatus, ZERO_FEEDBACK_MAX_AGE};
use crate::mit::{TimeoutBatchError, TimeoutCommissioning};
use crate::protocol::damiao;
use crate::transport::{CanTransport, MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS};

use super::engine::recovery::can_rx_time_to_monotonic;
use super::registers::REGISTER_REPLY_TIMEOUT;

#[derive(Clone, Copy)]
struct ReplyWindow {
    seq: u64,
    start: Instant,
    offset_ns: Option<i128>,
}

impl<C: CanTransport> DamiaoArmDriver<C> {
    fn drain_startup_rx(&mut self, id: u16) -> Result<(), ArmDriverError> {
        for _ in 0..8 {
            let drained = self.drain_register_rx(|driver, frame, rx_time| {
                if frame.id != 0x7FF
                    && damiao::parse_register_reply(frame).is_some_and(|reply| {
                        reply.motor_id == id && reply.rid == damiao::RID_TIMEOUT
                    })
                    && (driver.awaiting_rx_boundary
                        || rx_time.is_none_or(|time| {
                            can_rx_time_to_monotonic(&driver.can, time, driver.now()).is_err()
                        }))
                {
                    return Err(ArmDriverError::ProtocolStatic(
                        "startup TIMEOUT reply has no usable receive boundary",
                    ));
                }
                Ok(())
            })?;
            if drained && !self.awaiting_rx_boundary {
                return Ok(());
            }
        }
        Err(ArmDriverError::ProtocolStatic(
            "startup TIMEOUT RX queue did not drain",
        ))
    }

    fn clear_startup_reply_log(&mut self) {
        self.comm_reg_reply_len = 0;
        self.comm_reg_reply_overflow = false;
        self.register_replies.clear();
        self.register_reply_log.clear();
    }

    fn startup_timeout_reply(
        &self,
        id: u16,
        reply_id: u32,
        write: bool,
        window: Option<ReplyWindow>,
    ) -> Result<Option<u32>, ArmDriverError> {
        let ambiguous = ArmDriverError::ProtocolStatic("ambiguous startup TIMEOUT reply");
        if self.comm_reg_reply_overflow {
            return Err(ambiguous);
        }
        let mut matched = None;
        for reply in self.comm_reg_replies[..self.comm_reg_reply_len]
            .iter()
            .flatten()
        {
            if reply.motor_id != id || reply.rid != damiao::RID_TIMEOUT || reply.write != write {
                continue;
            }
            let Some(w) = window else {
                return Err(ambiguous);
            };
            let same_clock = match (w.offset_ns, reply.decode_offset_ns) {
                (Some(tx), Some(rx)) => (tx - rx).abs() <= MAX_REALTIME_MONOTONIC_OFFSET_DRIFT_NS,
                (None, None) => true,
                _ => false,
            };
            if matched.is_some()
                || !same_clock
                || reply.reply_id != reply_id
                || reply.rx_seq <= w.seq
                || reply.rx_at < w.start
                || reply.rx_at >= w.start + REGISTER_REPLY_TIMEOUT
            {
                return Err(ambiguous);
            }
            matched = Some(u32::from_le_bytes(reply.value));
        }
        Ok(matched)
    }

    /// Keep listening through the full window. A first reply alone cannot establish that an
    /// earlier request's unsequenced reply has not raced the current reply.
    fn finish_startup_exchange(
        &mut self,
        id: u16,
        reply_id: u32,
        write: bool,
        window: ReplyWindow,
        stamp: StopStamp,
    ) -> Result<u32, ArmDriverError> {
        self.flush_can_and_commit()?;
        loop {
            self.strict_stop_check(Some(stamp))?;
            let closing = self.now() >= window.start + REGISTER_REPLY_TIMEOUT;
            self.drain_startup_rx(id)?;
            let value = self.startup_timeout_reply(id, reply_id, write, Some(window))?;
            if write {
                self.startup_timeout_reply(id, reply_id, false, None)?;
            }
            if closing {
                return value.ok_or(ArmDriverError::ProtocolStatic(if write {
                    "startup TIMEOUT write did not acknowledge"
                } else {
                    "startup TIMEOUT read did not answer"
                }));
            }
            self.pause(Duration::from_micros(500));
        }
    }

    fn read_startup_timeout(
        &mut self,
        id: u16,
        reply_id: u32,
        stamp: StopStamp,
    ) -> Result<(u32, ReplyWindow), ArmDriverError> {
        self.drain_startup_rx(id)?;
        self.startup_timeout_reply(id, reply_id, false, None)?;
        self.ensure_release_tx_tick();
        let (_, seq, start, offset_ns) = self
            .send_with_commissioning_gate(
                TxKind::Refresh,
                Some(stamp),
                None,
                &mut || Ok(()),
                |_| Some(damiao::build_read_register_frame(id, damiao::RID_TIMEOUT)),
            )
            .map_err(|r| match r {
                Err(refusal) => Self::refusal_to_driver_err(refusal),
                Ok(code) => ArmDriverError::ProtocolStatic(code),
            })?;
        let window = ReplyWindow {
            seq,
            start,
            offset_ns,
        };
        let value = self.finish_startup_exchange(id, reply_id, false, window, stamp)?;
        Ok((value, window))
    }

    fn verify_startup_rest(&self, after: Instant, seq: u64) -> Result<(), ArmDriverError> {
        if self.is_enabled
            || self.is_enabling
            || !self.is_hardware_disarmed_confirmed()
            || !(0..self.motor_ids.len()).all(|k| {
                self.motor_status[k] == 0
                    && self.last_feedback_seq[k] > seq
                    && self.last_feedback_instant[k]
                        .is_some_and(|at| at > after && self.since(at) <= ZERO_FEEDBACK_MAX_AGE)
            })
        {
            return Err(ArmDriverError::ProtocolStatic(
                "startup TIMEOUT restore requires fresh disabled feedback from every axis",
            ));
        }
        Ok(())
    }

    fn gather_startup_write_evidence(
        &mut self,
        id: u16,
        reply_id: u32,
        stamp: StopStamp,
    ) -> Result<(Instant, u64, ReplyWindow), ArmDriverError> {
        self.clear_startup_reply_log();
        self.drain_startup_rx(id)?;
        let gate_start = self.now();
        let gate_seq = self.rx_seq;
        self.whole_arm_rest_window.reset();
        for round in 0..3 {
            if round != 0 {
                self.pause(Duration::from_millis(10));
            }
            self.ensure_release_tx_tick();
            let round_seq = self.rx_seq;
            self.control_release_id = self.control_release_id.wrapping_add(1).max(1);
            for k in 0..self.motor_ids.len() {
                let motor = self.motor_ids[k];
                self.send_with_retry(TxKind::Refresh, Some(stamp), None, false, |_| {
                    Some(damiao::build_refresh_frame(motor))
                })
                .map_err(Self::refusal_to_driver_err)?;
            }
            self.flush_can_and_commit()?;
            let deadline = self.now() + REGISTER_REPLY_TIMEOUT;
            loop {
                self.drain_startup_rx(id)?;
                self.startup_timeout_reply(id, reply_id, false, None)?;
                if self
                    .last_feedback_seq
                    .iter()
                    .take(self.motor_ids.len())
                    .all(|&seq| seq > round_seq)
                {
                    break;
                }
                if self.now() >= deadline {
                    return Err(ArmDriverError::ProtocolStatic(
                        "startup TIMEOUT status poll expired",
                    ));
                }
                self.pause(Duration::from_micros(500));
            }
            self.verify_startup_rest(gate_start, round_seq)?;
        }
        let (value, window) = self.read_startup_timeout(id, reply_id, stamp)?;
        if value != 0 {
            return Err(ArmDriverError::Protocol(format!(
                "startup TIMEOUT changed to {value} on motor 0x{id:X}",
            )));
        }
        Ok((gate_start, gate_seq, window))
    }

    fn send_startup_timeout_write(
        &mut self,
        id: u16,
        reply_id: u32,
        counts: u32,
        stamp: StopStamp,
        estop_ok: &mut dyn FnMut() -> Result<(), ArmDriverError>,
    ) -> Result<ReplyWindow, ArmDriverError> {
        for attempt in 0..=3 {
            self.strict_stop_check(Some(stamp))?;
            estop_ok()?;
            let (gate_start, seq, read) =
                self.gather_startup_write_evidence(id, reply_id, stamp)?;
            self.ensure_release_tx_tick();
            let mut gate_error = None;
            let sent = self.send(
                TxKind::ModeWrite,
                Some(stamp),
                None,
                false,
                ContinuityBypass::None,
                Some(&mut |driver| {
                    let check = (|| {
                        estop_ok()?;
                        driver.drain_startup_rx(id)?;
                        driver.strict_stop_check(Some(stamp))?;
                        driver.verify_startup_rest(gate_start, seq)?;
                        if driver.rest_envelope.is_none()
                            || driver.evaluate_rest_pose_gate() != RestPoseGateStatus::Confirmed
                            || driver.startup_timeout_reply(id, reply_id, false, Some(read))?
                                != Some(0)
                        {
                            return Err(ArmDriverError::ProtocolStatic(
                                "startup TIMEOUT write lost rest or register evidence",
                            ));
                        }
                        Ok(())
                    })();
                    check.map_err(|error| {
                        gate_error = Some(error);
                        "startup TIMEOUT gate refused"
                    })
                }),
                &mut None,
                |_| {
                    Some(damiao::build_write_register_u32_frame(
                        id,
                        damiao::RID_TIMEOUT,
                        counts,
                    ))
                },
            );
            match sent {
                Ok((_, seq, start, offset_ns)) => {
                    return Ok(ReplyWindow {
                        seq,
                        start,
                        offset_ns,
                    })
                }
                Err(TxRefusal::Transport(e))
                    if e.is_tx_backpressure() && !self.rt_no_sleep && attempt < 3 =>
                {
                    self.pause(Duration::from_micros(100));
                    self.drain_startup_rx(id)?;
                    self.startup_timeout_reply(id, reply_id, false, Some(read))?;
                }
                Err(r) => return Err(gate_error.unwrap_or_else(|| Self::refusal_to_driver_err(r))),
            }
        }
        unreachable!("the final attempt returns a result")
    }

    pub(super) fn commission_startup_timeout_zero_only_impl(
        &mut self,
        i: usize,
        counts: u32,
        gather_done_at: Instant,
        estop_ok: &mut dyn FnMut() -> Result<(), ArmDriverError>,
    ) -> Result<TimeoutCommissioning, TimeoutBatchError> {
        let pre_err = |error| TimeoutBatchError {
            applied: Vec::new(),
            uncertain: Vec::new(),
            not_attempted: vec![i],
            error,
        };
        let post_err = |error| TimeoutBatchError {
            applied: Vec::new(),
            uncertain: vec![i],
            not_attempted: Vec::new(),
            error,
        };
        let Some(&id) = self.motor_ids.get(i) else {
            return Err(pre_err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: i + 1,
            }));
        };
        if !(1..=crate::mit::MAX_TIMEOUT_COUNTS).contains(&counts)
            || self.is_enabled
            || self.is_enabling
        {
            return Err(pre_err(ArmDriverError::ProtocolStatic(
                "startup TIMEOUT restore needs valid counts and torque off",
            )));
        }
        let stamp = self.current_stop_stamp();
        self.strict_stop_check(Some(stamp))
            .and_then(|()| estop_ok())
            .map_err(pre_err)?;
        let before = self.identity_of(i).map_err(pre_err)?;
        if before.reply_id != before.mst_id
            || before.timeout_raw != 0
            || self.now() < gather_done_at
        {
            return Err(pre_err(ArmDriverError::ProtocolStatic(
                "startup TIMEOUT identity or zero readback changed",
            )));
        }
        let window = self
            .send_startup_timeout_write(id, before.mst_id, counts, stamp, estop_ok)
            .map_err(pre_err)?;
        self.clear_startup_reply_log();
        let ack_raw = self
            .finish_startup_exchange(id, before.mst_id, true, window, stamp)
            .map_err(post_err)?;
        let (timeout, read_window) = self
            .read_startup_timeout(id, before.mst_id, stamp)
            .map_err(post_err)?;
        let readback = self
            .identity_with_timeout(i, Some(timeout))
            .map_err(post_err)?;
        self.drain_startup_rx(id).map_err(post_err)?;
        self.strict_stop_check(Some(stamp)).map_err(post_err)?;
        self.startup_timeout_reply(id, before.mst_id, true, Some(window))
            .and_then(|_| self.startup_timeout_reply(id, before.mst_id, false, Some(read_window)))
            .map_err(post_err)?;
        if ack_raw != counts
            || timeout != counts
            || readback.reply_id != before.reply_id
            || readback.esc_id != before.esc_id
            || readback.mst_id != before.mst_id
            || readback.sw_ver != before.sw_ver
        {
            return Err(post_err(ArmDriverError::Protocol(format!(
                "TIMEOUT ACK {ack_raw}, readback {timeout}, requested {counts}, or motor identity changed",
            ))));
        }
        Ok(TimeoutCommissioning {
            before,
            written_raw: counts,
            ack_raw,
            readback,
            unit_us: damiao::TIMEOUT_UNIT_US_DOCUMENTED,
            unit_verified: false,
        })
    }
}
