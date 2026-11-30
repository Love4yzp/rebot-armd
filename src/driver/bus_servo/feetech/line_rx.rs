//! RX-only intake for the Feetech line, including echo removal and reply attribution.

use std::time::{Duration, Instant};

use crate::transport::{BoundedIoError, Transport};

use super::codec::{parse_response_ref, FeetechRefParseError};
use super::line::{Line, LINE_IDLE_QUIET, RX_CAPACITY};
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
                .is_some_and(|exchange| now >= exchange.expires_at)
            {
                self.finish_exchange(false);
            }
            self.parse_steps += 1;
            if self.consume_rx(now, out, &mut result) {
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
            self.input_len += read;
            self.read_bytes += read;
        }
        Ok(result)
    }

    fn observe_empty(&mut self) -> bool {
        let now = self.clock_now();
        if self.input_len != 0 && self.exchange.is_none() && now >= self.wire_end_hi {
            // A partial frame with no owning request is retired by the parser on the next pump.
            self.quarantine(now);
        }
        if self.input_len != 0 || now < self.wire_end_hi {
            return false;
        }
        self.echo_len = 0;
        if self
            .quarantine_since
            .is_some_and(|since| now.saturating_duration_since(since) >= LINE_IDLE_QUIET)
            && self.transport.tx_outq_bytes() == Some(0)
        {
            self.quarantine_since = None;
        }
        true
    }

    fn consume_rx(&mut self, now: Instant, out: &mut RxSinkBuf, result: &mut PumpOutcome) -> bool {
        if self.input_len == 0 {
            return false;
        }
        let input = &self.input[..self.input_len];
        if self.echo_len != 0 {
            let len = self.echo_len.min(input.len());
            if input[..len] == self.echo[..len] {
                if len < self.echo_len && (!self.is_quarantined() || now < self.wire_end_hi) {
                    return false;
                }
                self.echo_len = 0;
                self.consume_prefix(len);
                return true;
            }
            self.echo_len = 0;
        }

        // The codec can resynchronize internally. Account for discarded noise here
        // before allowing a following frame to participate in an exchange.
        if input[0] != 0xff || input.get(1).is_some_and(|byte| *byte != 0xff) {
            self.consume_prefix(1);
            self.quarantine(now);
            result.saw_surplus = true;
            return true;
        }
        let (packet, consumed) = match parse_response_ref(input) {
            Ok(parsed) => parsed,
            Err(FeetechRefParseError::Incomplete)
                if !self.is_quarantined() || now < self.wire_end_hi =>
            {
                return false;
            }
            Err(_) => {
                self.consume_prefix(1);
                self.quarantine(now);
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
        if self.is_stale_torque_reply(&frame) {
            // Valid frames of another shape cannot satisfy the sequence. Record
            // foreign activity for position attribution while leaving this read open.
            self.note_foreign_activity(now);
            return true;
        }
        if !self.attribute(&mut frame) {
            frame.surplus = true;
            self.quarantine(now);
            result.saw_surplus = true;
        }
        let _ = out.push(frame);
        true
    }

    fn is_stale_torque_reply(&self, frame: &RxFrame) -> bool {
        self.exchange.as_ref().is_some_and(|exchange| {
            exchange.torque_read
                && frame.id < BROADCAST_ID
                && (3..=10).contains(&frame.params_len)
                && (frame.params_len != exchange.params_len
                    || !exchange
                        .ids
                        .iter()
                        .enumerate()
                        .any(|(index, &id)| frame.id == id && exchange.targets & (1 << index) != 0))
        })
    }

    fn attribute(&mut self, frame: &mut RxFrame) -> bool {
        let Some(exchange) = self.exchange.as_mut() else {
            return false;
        };
        if frame.params_len != exchange.params_len {
            return false;
        }
        let Some(index) = exchange
            .ids
            .iter()
            .enumerate()
            .position(|(index, &id)| id == frame.id && exchange.remaining & (1 << index) != 0)
        else {
            return false;
        };
        exchange.remaining &= !(1 << index);
        frame.attributed = true;
        frame.req_started_at = Some(exchange.started_at);
        frame.request_register = exchange.register;
        if exchange.remaining == 0 {
            self.exchange = None;
        }
        true
    }

    fn consume_prefix(&mut self, len: usize) {
        self.input.copy_within(len..self.input_len, 0);
        self.input_len -= len;
    }
}
