//! RX-only intake for the Feetech line, including echo removal and reply attribution.

use std::time::{Duration, Instant};

use crate::transport::{BoundedIoError, Transport};

use super::codec::{parse_response_ref, FeetechRefParseError};
use super::line::{Line, RX_CAPACITY};
use super::line_shapes::{
    EchoMode, ExchangeKind, PumpBudget, QuarantineReason, QUARANTINE_ATTEMPT_GUARD,
    QUARANTINE_QUIET_WINDOW,
};
use super::line_types::{PumpOutcome, RxFrame, RxSinkBuf};
use super::table::BROADCAST_ID;

impl<T: Transport> Line<T> {
    pub fn pump_rt(&mut self, out: &mut RxSinkBuf) -> Result<PumpOutcome, BoundedIoError> {
        self.pump(out, &mut || true, false)
    }

    /// Stop processing at the first authorization failure in a fenced post-output phase.
    pub fn pump_after_output(
        &mut self,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        self.pump(out, allow, true)
    }

    fn pump(
        &mut self,
        out: &mut RxSinkBuf,
        allow: &mut dyn FnMut() -> bool,
        bounded_wait: bool,
    ) -> Result<PumpOutcome, BoundedIoError> {
        let mut result = PumpOutcome::default();
        let Some(io) = self.release else {
            return Ok(result);
        };
        self.used.rx_drained = false;
        let cutoff = self.cutoff(io);
        let wait_cap = (self.clock_now() + Duration::from_micros(3500)).min(cutoff);
        let mut timed_read_expired = false;
        while self.used.rx < io.rx_remaining
            && self.parse_steps < RX_CAPACITY as u16
            && !out.is_full()
        {
            if self.clock_now() >= cutoff || !allow() {
                break;
            }
            let now = self.clock_now();
            if now >= cutoff {
                break;
            }
            if self
                .exchange
                .as_ref()
                .is_some_and(|exchange| !exchange.explicit_close && now >= exchange.expires_at)
            {
                self.finish_exchange(false);
            }
            self.parse_steps += 1;
            if self.consume_rx(now, out, &mut result, false) {
                self.used.rx += 1;
                continue;
            }
            if self.read_attempts >= 8
                || self.read_bytes == RX_CAPACITY
                || self.input_len == RX_CAPACITY
            {
                break;
            }

            let start = self.input_len;
            let end = (start + RX_CAPACITY - self.read_bytes).min(RX_CAPACITY);
            if !allow() || self.clock_now() >= cutoff {
                break;
            }
            self.read_attempts += 1;
            result.probes_used += 1;
            let mut read = self
                .transport
                .try_read_nonblocking(&mut self.input[start..end])
                .inspect_err(|_| self.used.rx += 1)?;
            if read == 0 {
                let wait_until = self
                    .exchange
                    .as_ref()
                    .map_or(self.wire_end_hi, |exchange| exchange.expires_at)
                    .min(wait_cap);
                if !allow() || self.clock_now() >= cutoff {
                    break;
                }
                if bounded_wait
                    && !timed_read_expired
                    && self.read_attempts < 8
                    && self.clock_now() < wait_until
                {
                    self.read_attempts += 1;
                    result.probes_used += 1;
                    match self.transport.read_bounded_fenced(
                        &mut self.input[start..end],
                        wait_until,
                        allow,
                    ) {
                        Ok(0) | Err(BoundedIoError::Unsupported) => {
                            // Only a separate nonblocking probe can establish emptiness.
                            timed_read_expired = true;
                            continue;
                        }
                        Ok(count) => read = count,
                        Err(BoundedIoError::Fenced) => {
                            self.used.rx += 1;
                            result.fenced = true;
                            break;
                        }
                        Err(error) => {
                            self.used.rx += 1;
                            return Err(error);
                        }
                    }
                } else {
                    result.saw_empty = self.observe_empty();
                    self.used.rx_drained = result.saw_empty;
                    break;
                }
            }
            if read > end - start {
                self.used.rx += 1;
                return Err(BoundedIoError::TransportFault("FEETECH_INVALID_RX_LENGTH"));
            }
            timed_read_expired = false;
            let rx_now = self.clock_now();
            self.input_len += read;
            self.read_bytes += read;
            if self.is_quarantined() && self.exchange.is_none() {
                self.note_foreign_activity(rx_now);
            }
        }
        Ok(result)
    }

    /// Rate-independent bounded RX pump metering every empty, bounded, and final transport probe
    /// against `budget.max_probes` and outer release RX limits without renewal.
    #[allow(dead_code)] // Dormant A1 Line API pending A2a/A2b activation.
    pub fn pump_bounded(&mut self, budget: PumpBudget, out: &mut RxSinkBuf, allow: &mut dyn FnMut() -> bool) -> Result<PumpOutcome, BoundedIoError> {
        let mut result = PumpOutcome::default();
        let Some(io) = self.release else { return Ok(result); };
        self.used.rx_drained = false;
        let (hard_cutoff, mut timed_read_expired) = (self.cutoff(io), false);
        let cutoff = budget.deadline.min(hard_cutoff);
        while self.parse_steps < RX_CAPACITY as u16 && !out.is_full() {
            let now = self.clock_now();
            if !allow() { result.fenced = true; break; }
            if self.input_len != 0 {
                self.parse_steps += 1;
                if self.consume_rx(now, out, &mut result, true) { continue; }
            }
            if now >= hard_cutoff || (now >= cutoff && !timed_read_expired) { break; }
            if result.probes_used >= budget.max_probes || self.used.rx >= io.rx_remaining || self.read_bytes >= RX_CAPACITY || self.input_len >= RX_CAPACITY {
                result.budget_exhausted = true;
                break;
            }
            let (start, end) = (self.input_len, (self.input_len + RX_CAPACITY - self.read_bytes).min(RX_CAPACITY));
            result.probes_used += 1;
            self.used.rx += 1;
            let mut read = self.transport.try_read_nonblocking(&mut self.input[start..end])?;
            if read == 0 {
                let now_after = self.clock_now();
                let needs_wait = self.echo_len != 0 || self.exchange.as_ref().is_some_and(|e| e.remaining != 0) || self.input_len != 0 || now_after < self.wire_end_hi;
                let wait_until = match &self.exchange {
                    Some(e) => e.expires_at.min(cutoff),
                    None if self.echo_len != 0 => cutoff,
                    None => self.wire_end_hi.min(cutoff),
                };
                if !allow() { result.fenced = true; break; }
                if budget.allow_bounded_wait && needs_wait && !timed_read_expired && now_after < wait_until {
                    if result.probes_used >= budget.max_probes || self.used.rx >= io.rx_remaining {
                        result.budget_exhausted = true;
                        break;
                    }
                    result.probes_used += 1;
                    self.used.rx += 1;
                    match self.transport.read_bounded_fenced(&mut self.input[start..end], wait_until, allow) {
                        Ok(0) | Err(BoundedIoError::Unsupported) => { timed_read_expired = true; continue; }
                        Ok(count) => read = count,
                        Err(BoundedIoError::Fenced) => { result.fenced = true; break; }
                        Err(error) => return Err(error),
                    }
                } else {
                    result.saw_empty = self.observe_empty();
                    self.used.rx_drained = result.saw_empty;
                    break;
                }
            }
            if read > end - start { return Err(BoundedIoError::TransportFault("FEETECH_INVALID_RX_LENGTH")); }
            timed_read_expired = false;
            let rx_now = self.clock_now();
            self.input_len += read;
            self.read_bytes += read;
            if self.is_quarantined() && self.exchange.is_none() { self.note_foreign_activity(rx_now); }
        }
        Ok(result)
    }

    fn observe_empty(&mut self) -> bool {
        let now = self.clock_now();
        if self.input_len != 0 && self.exchange.is_none() && now >= self.wire_end_hi {
            self.quarantine(now, QuarantineReason::ParserNotAtBoundary);
        }
        if self.input_len != 0 || now < self.wire_end_hi { return false; }
        if self.echo_len != 0 {
            if self.echo_mode == EchoMode::Required || self.echo_matched != 0 { return false; }
            self.echo_len = 0; self.echo_matched = 0;
        }
        if self.transport.tx_outq_bytes() != Some(0) { return false; }
        if let (Some(a), Some(q)) = (self.quarantine_attempt_since, self.quarantine_quiet_since) {
            if now.saturating_duration_since(a) >= QUARANTINE_ATTEMPT_GUARD && now.saturating_duration_since(q) >= QUARANTINE_QUIET_WINDOW {
                self.quarantine_attempt_since = None; self.quarantine_quiet_since = None; self.quarantine_reason = None;
            }
        }
        true
    }

    fn consume_rx(&mut self, now: Instant, out: &mut RxSinkBuf, result: &mut PumpOutcome, strict_mode: bool) -> bool {
        if self.input_len == 0 {
            return false;
        }
        if self.echo_len != 0 {
            let cmp = (self.echo_len - self.echo_matched).min(self.input_len);
            if self.input[..cmp] == self.echo[self.echo_matched..self.echo_matched + cmp] {
                self.consume_prefix(cmp);
                self.echo_matched += cmp;
                if self.echo_matched == self.echo_len {
                    self.echo_len = 0;
                    self.echo_matched = 0;
                    result.echo_complete = true;
                }
                return true;
            }
            if self.echo_mode == EchoMode::Optional && self.echo_matched == 0 {
                self.echo_len = 0;
                self.echo_matched = 0;
            } else {
                self.consume_prefix(1);
                self.quarantine(now, QuarantineReason::EchoMismatch);
                result.saw_surplus = true;
                return true;
            }
        }

        let input = &self.input[..self.input_len];
        if input[0] != 0xff || input.get(1).is_some_and(|byte| *byte != 0xff) {
            self.consume_prefix(1);
            self.quarantine(now, QuarantineReason::ForeignActivity);
            result.saw_surplus = true;
            return true;
        }
        let (packet, consumed) = match parse_response_ref(input) {
            Ok(parsed) => parsed,
            Err(FeetechRefParseError::Incomplete) if !self.is_quarantined() || now < self.wire_end_hi => return false,
            Err(_) => {
                self.consume_prefix(1);
                self.quarantine(now, QuarantineReason::ForeignActivity);
                result.saw_surplus = true;
                return true;
            }
        };
        let mut frame = RxFrame::empty(now);
        frame.id = packet.id;
        frame.error = packet.error;
        frame.params_len = packet.params.len() as u8;
        let len = packet.params.len().min(frame.params.len());
        frame.params[..len].copy_from_slice(&packet.params[..len]);
        self.consume_prefix(consumed);
        if !strict_mode && self.is_stale_torque_reply(&frame) {
            // Valid frames of another shape cannot satisfy the sequence. Record
            // foreign activity for position attribution while leaving this read open.
            self.note_foreign_activity(now);
            return true;
        }
        if !self.attribute(&mut frame, now, result) {
            frame.surplus = true;
            self.quarantine(now, QuarantineReason::SurplusOrUnexpectedFrame);
            result.saw_surplus = true;
        }
        let _ = out.push(frame);
        true
    }

    fn is_stale_torque_reply(&self, frame: &RxFrame) -> bool {
        self.exchange.as_ref().is_some_and(|exchange| {
            exchange.kind == ExchangeKind::TorqueRead
                && frame.id < BROADCAST_ID
                && (3..=10).contains(&frame.params_len)
                && (frame.params_len != exchange.params_len
                    || !exchange
                        .ids
                        .iter()
                        .take(usize::from(exchange.count))
                        .enumerate()
                        .any(|(index, &id)| frame.id == id && exchange.targets & (1 << index) != 0))
        })
    }

    fn attribute(&mut self, frame: &mut RxFrame, now: Instant, result: &mut PumpOutcome) -> bool {
        let Some(exchange) = self.exchange.as_mut() else {
            return false;
        };
        if now >= exchange.expires_at || frame.params_len != exchange.params_len {
            return false;
        }
        let Some(index) = exchange
            .ids
            .iter()
            .take(usize::from(exchange.count))
            .enumerate()
            .position(|(index, &id)| id == frame.id && exchange.remaining & (1 << index) != 0)
        else {
            return false;
        };
        let bit = 1u8 << index;
        exchange.remaining &= !bit;
        let late = exchange.positive_cutoff.is_some_and(|cut| now >= cut);
        if late { exchange.late_replied |= bit; } else { exchange.timely_replied |= bit; }
        frame.attributed = true;
        frame.late = late;
        frame.tx_class = Some(exchange.class);
        frame.exchange_kind = Some(exchange.kind);
        frame.request_params_len = exchange.params_len;
        frame.target_index = Some(index as u8);
        frame.req_started_at = Some(exchange.started_at);
        frame.request_register = exchange.register;
        if exchange.remaining == 0 {
            result.exchange_complete = true;
            if !exchange.explicit_close {
                self.exchange = None;
            }
        }
        true
    }

    fn consume_prefix(&mut self, len: usize) {
        self.input.copy_within(len..self.input_len, 0);
        self.input_len -= len;
    }
}
