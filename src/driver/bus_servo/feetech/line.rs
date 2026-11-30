//! Single owner of bounded Feetech transactions on a half-duplex line.

use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::driver::rt_contract::{ReleaseIo, ReleaseIoUsed};
use crate::transport::{BoundedIoError, DriverClock, Transport, TransportError};

use super::codec::{build_set_torque_array, calculate_checksum};
use super::line_types::ExchangeSpec;
use super::table::{BROADCAST_ID, INST_READ, INST_SYNC_READ, INST_SYNC_WRITE, REG_TORQUE_ENABLE};
use super::torque_sequence::LENGTHS;

use super::line_types::{FenceSources, Tx, TxClass, TxFence, TxRefusal};

const TX_LIMIT: u16 = 3;
const RX_LIMIT: u16 = 64;
const HOLD_RESERVE: Duration = Duration::from_millis(2);
const REPLY_WINDOW: Duration = Duration::from_millis(30);
const TX_WINDOW: Duration = Duration::from_millis(3);
pub(super) const LINE_IDLE_QUIET: Duration = Duration::from_millis(20);
pub(super) const MAX_PACKET: usize = 64;
pub(super) const RX_CAPACITY: usize = 256;

pub struct Line<T: Transport> {
    pub(super) transport: T,
    clock: Option<Arc<dyn DriverClock>>,
    pub(super) release: Option<ReleaseIo>,
    pub(super) used: ReleaseIoUsed,
    ordinary_attempts: u16,
    protective_attempted: bool,
    pub(super) staged_cutoff: Option<Instant>,
    hold_owed: bool,
    pub(super) exchange: Option<ExchangeSpec>,
    pub(super) quarantine_since: Option<Instant>,
    pub(super) wire_end_hi: Instant,
    pub(super) echo: [u8; MAX_PACKET],
    pub(super) echo_len: usize,
    pub(super) input: [u8; RX_CAPACITY],
    pub(super) input_len: usize,
    pub(super) read_bytes: usize,
    pub(super) read_attempts: u8,
    pub(super) parse_steps: u16,
}

impl<T: Transport> Line<T> {
    pub fn new(transport: T) -> Self {
        let clock = transport.clock();
        let now = clock
            .as_ref()
            .map_or_else(Instant::now, |clock| clock.now());
        Self {
            transport,
            clock,
            release: None,
            used: ReleaseIoUsed {
                rx: 0,
                tx: 0,
                rx_drained: false,
            },
            ordinary_attempts: 0,
            protective_attempted: false,
            staged_cutoff: None,
            hold_owed: false,
            exchange: None,
            quarantine_since: None,
            wire_end_hi: now,
            echo: [0; MAX_PACKET],
            echo_len: 0,
            input: [0; RX_CAPACITY],
            input_len: 0,
            read_bytes: 0,
            read_attempts: 0,
            parse_steps: 0,
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    pub fn transport_mut(&mut self) -> &mut T {
        debug_assert!(self.release.is_none());
        &mut self.transport
    }

    /// Legacy sending is available outside executor-managed releases.
    pub fn legacy_write_all(&mut self, bytes: &[u8]) -> Result<(), TransportError> {
        if self.release.is_some() {
            return Err(TransportError::WouldBlock);
        }
        self.transport.write_all(bytes)
    }

    pub fn clock_now(&self) -> Instant {
        self.clock
            .as_ref()
            .map_or_else(Instant::now, |clock| clock.now())
    }

    pub fn begin_release(&mut self, mut io: ReleaseIo) {
        io.rx_remaining = io.rx_remaining.min(RX_LIMIT);
        io.tx_remaining = io.tx_remaining.min(TX_LIMIT);
        self.release = Some(io);
        self.staged_cutoff = None;
        self.used = ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: false,
        };
        self.ordinary_attempts = 0;
        self.protective_attempted = false;
        self.read_bytes = 0;
        self.read_attempts = 0;
        self.parse_steps = 0;
    }

    pub fn end_release(&mut self) -> ReleaseIoUsed {
        self.release = None;
        self.staged_cutoff = None;
        self.used
    }

    pub fn usage(&self) -> (u16, u16) {
        (self.used.rx, self.used.tx)
    }

    pub fn tighten(&mut self, rx: u16, tx: u16) {
        if let Some(io) = &mut self.release {
            io.rx_remaining = io.rx_remaining.min(self.used.rx.saturating_add(rx));
            io.tx_remaining = io
                .tx_remaining
                .min(self.ordinary_attempts.saturating_add(tx));
        }
    }

    pub fn tighten_rx(&mut self, rx: u16) {
        self.tighten(rx, u16::MAX);
    }

    pub fn set_tx_release_deadline(&mut self, deadline: Option<Instant>) {
        self.staged_cutoff = deadline;
    }

    pub fn set_hold_owed(&mut self, owed: bool) {
        self.hold_owed = owed;
    }

    pub fn has_exchange(&self) -> bool {
        self.exchange.is_some()
    }

    pub fn is_quarantined(&self) -> bool {
        self.quarantine_since.is_some()
    }

    pub fn finish_exchange(&mut self, completed_ok: bool) {
        if self.exchange.take().is_some() && !completed_ok {
            self.quarantine(self.clock_now());
        }
    }

    pub(super) fn quarantine(&mut self, at: Instant) {
        self.exchange = None;
        self.note_foreign_activity(at);
    }

    pub(super) fn note_foreign_activity(&mut self, at: Instant) {
        self.quarantine_since = Some(at.max(self.wire_end_hi));
    }

    pub(super) fn cutoff(&self, io: ReleaseIo) -> Instant {
        self.staged_cutoff
            .map_or(io.tx_cutoff, |staged| staged.min(io.tx_cutoff))
    }

    /// Sends at most one packet and never reads RX. The next intake owns echo and replies.
    #[allow(clippy::too_many_arguments)]
    pub fn tx_rt(
        &mut self,
        class: TxClass,
        packet: &[u8],
        fence: &TxFence,
        sources: &FenceSources<'_>,
        caller_deadline: Option<Instant>,
        expect_reply: bool,
    ) -> Tx {
        let protective = class == TxClass::TorqueOffProtective;
        let torque_read = class == TxClass::TorqueRead;
        let now = self.clock_now();
        let deadline = match self.admit_tx(class, now, caller_deadline) {
            Ok(deadline) => deadline,
            Err(refusal) => return Tx::NotSent(refusal),
        };
        if !valid_packet(packet)
            || protective && (expect_reply || !is_protective_disable(packet))
            || torque_read && !is_sequenced_read(packet)
            || matches!(packet[4], INST_READ | INST_SYNC_READ) && !expect_reply
        {
            return Tx::NotSent(TxRefusal::Io(BoundedIoError::TransportFault(
                "FEETECH_INVALID_TX_PACKET",
            )));
        }
        let prospective_exchange = expect_reply
            .then(|| ExchangeSpec::from_request(packet, now, now + REPLY_WINDOW, torque_read))
            .flatten();
        if expect_reply
            && prospective_exchange
                .as_ref()
                .is_none_or(|exchange| torque_read != LENGTHS.contains(&exchange.params_len))
        {
            return Tx::NotSent(TxRefusal::Io(BoundedIoError::TransportFault(
                "FEETECH_INVALID_EXCHANGE",
            )));
        }
        if !sources.check(class, fence, now, true) {
            return Tx::NotSent(TxRefusal::Fence);
        }
        let wire_budget = self.transport.tx_wire_budget(packet.len());
        if deadline.saturating_duration_since(now) < wire_budget {
            return Tx::NotSent(TxRefusal::WouldNotFit);
        }
        self.used.tx += 1;
        if protective {
            self.protective_attempted = true;
        } else {
            self.ordinary_attempts += 1;
        }

        let clock = &self.clock;
        let mut check_fence = || {
            let now = clock.as_ref().map_or_else(Instant::now, |c| c.now());
            sources.check(class, fence, now, true)
        };
        match self
            .transport
            .write_bounded_fenced(packet, deadline, &mut check_fence)
        {
            Ok(()) => {
                self.record_accepted(packet, wire_budget, prospective_exchange, protective, class)
            }
            Err(BoundedIoError::ShortWrite { .. }) => {
                let at = self.clock_now();
                self.wire_end_hi = at + wire_budget;
                self.used.rx_drained = false;
                self.echo_len = 0;
                self.quarantine(at);
                Tx::Unproven { at }
            }
            Err(BoundedIoError::BudgetExhausted) => Tx::NotSent(TxRefusal::WouldNotFit),
            Err(BoundedIoError::Fenced) => Tx::NotSent(TxRefusal::Fence),
            Err(error) => Tx::NotSent(TxRefusal::Io(error)),
        }
    }

    fn admit_tx(
        &self,
        class: TxClass,
        now: Instant,
        caller_deadline: Option<Instant>,
    ) -> Result<Instant, TxRefusal> {
        let io = self.release.ok_or(TxRefusal::NoBudget)?;
        if !self.transport.supports_bounded_io() {
            return Err(TxRefusal::Io(BoundedIoError::Unsupported));
        }
        let protective = class == TxClass::TorqueOffProtective;
        let mut deadline = now + TX_WINDOW;
        if protective {
            if self.protective_attempted {
                return Err(TxRefusal::NoBudget);
            }
        } else {
            if self.ordinary_attempts >= io.tx_remaining {
                return Err(TxRefusal::NoBudget);
            }
            if self.hold_owed && matches!(class, TxClass::Read | TxClass::Motion) {
                return Err(TxRefusal::HoldOwed);
            }
            if (self.is_quarantined() && class != TxClass::TorqueRead)
                || self.has_exchange()
                || self.echo_len != 0
                || self.input_len != 0
                || !self.used.rx_drained
            {
                return Err(TxRefusal::Quarantine);
            }
            let mut cutoff = self.cutoff(io);
            if matches!(class, TxClass::Read | TxClass::Motion | TxClass::TorqueRead) {
                if cutoff.saturating_duration_since(now) <= HOLD_RESERVE {
                    return Err(TxRefusal::NoBudget);
                }
                cutoff -= HOLD_RESERVE;
            }
            deadline = deadline.min(cutoff);
        }
        if let Some(caller_deadline) = caller_deadline {
            deadline = deadline.min(caller_deadline);
        }
        if now >= deadline {
            return Err(TxRefusal::NoBudget);
        }
        Ok(deadline)
    }

    fn record_accepted(
        &mut self,
        packet: &[u8],
        wire_budget: Duration,
        exchange: Option<ExchangeSpec>,
        protective: bool,
        class: TxClass,
    ) -> Tx {
        let at = self.clock_now();
        let closed = self.is_quarantined() || self.has_exchange() || self.input_len != 0;
        self.used.rx_drained = false;
        self.wire_end_hi = at + wire_budget;
        self.echo[..packet.len()].copy_from_slice(packet);
        self.echo_len = packet.len();
        if protective && closed {
            // Own TX extends the wire-settled boundary. Preserve the last
            // ambiguous or foreign RX anchor on a line that was already closed.
            if !self.is_quarantined() {
                self.quarantine(at);
            }
            return Tx::Unproven { at };
        }
        if class == TxClass::Hold {
            self.set_hold_owed(false);
        }
        self.exchange = exchange.map(|mut exchange| {
            exchange.started_at = at;
            exchange.expires_at = at + REPLY_WINDOW;
            exchange
        });
        Tx::Proven { at }
    }
}

fn valid_packet(packet: &[u8]) -> bool {
    (6..=MAX_PACKET).contains(&packet.len())
        && packet.starts_with(&[0xff, 0xff])
        && usize::from(packet[3]) + 4 == packet.len()
        && calculate_checksum(
            packet[2],
            packet[3],
            packet[4],
            &packet[5..packet.len() - 1],
        ) == packet[packet.len() - 1]
}

/// Exempt writes can only de-energize axes. A broadcast-addressed SYNC_WRITE
/// names a subset explicitly; the ordinary broadcast WRITE targets every axis.
fn is_protective_disable(packet: &[u8]) -> bool {
    if packet == build_set_torque_array(BROADCAST_ID, false) {
        return true;
    }
    let [0xff, 0xff, BROADCAST_ID, _, INST_SYNC_WRITE, REG_TORQUE_ENABLE, 1, entries @ .., _] =
        packet
    else {
        return false;
    };
    !entries.is_empty()
        && entries.len().is_multiple_of(2)
        && entries.chunks_exact(2).enumerate().all(|(index, entry)| {
            entry[0] < BROADCAST_ID
                && entry[1] == 0
                && !entries[..index * 2]
                    .chunks_exact(2)
                    .any(|previous| previous[0] == entry[0])
        })
}

fn is_sequenced_read(packet: &[u8]) -> bool {
    matches!(
        packet,
        [0xff, 0xff, BROADCAST_ID, _, INST_SYNC_READ, REG_TORQUE_ENABLE, len, _, ..]
            if LENGTHS.contains(len)
    )
}
