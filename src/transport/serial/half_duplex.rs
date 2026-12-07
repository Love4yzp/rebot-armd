//! Half-duplex bounded serial I/O and recovery state machine for FashionStar UART/RS-485 buses.
//!
//! Qualification status: `doc_based_unqualified`.
//! Wire transmission durations use exact UART 8N1 math (`10 bits/byte`); adapter FIFO latency,
//! servo reply turnaround, device parser reset quiet time, and transceiver turnaround are
//! hardware-dependent and exposed as profile fields with conservative defaults to be measured on
//! target hardware.

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::protocol::fashionstar as wire;
use crate::transport::serial::serial_wire_time;
use crate::transport::TransportError;

/// Explicit qualification tag for the FashionStar bounded serial transport.
/// Hardware qualification requires bench capture on real servos and target USB-UART/RS-485 bridges.
pub const HALF_DUPLEX_QUALIFICATION: &str = "doc_based_unqualified";

/// Maximum nonblocking reads performed in a single `recover()` poll so RT calls stay O(1)-bounded.
const MAX_RECOVERY_DRAIN_READS: usize = 16;

/// Fixed scratch buffer size for passive FashionStar reply observation (zero heap allocation).
const REPLY_OBS_CAPACITY: usize = 64;

/// Conservative defaults for `doc_based_unqualified` FashionStar half-duplex timing.
/// Every duration below must be measured on target hardware before claiming hardware qualification.
pub const DEFAULT_RX_FIFO_DRAIN_ALLOWANCE: Duration = Duration::from_millis(2);
pub const DEFAULT_REPLY_WIRE_WINDOW: Duration = Duration::from_millis(5);
pub const DEFAULT_DEVICE_PARSER_RESET_QUIET: Duration = Duration::from_millis(10);
pub const DEFAULT_RX_TO_TX_TURNAROUND: Duration = Duration::from_micros(200);

/// Hardware-tunable half-duplex timing profile for FashionStar serial buses (`doc_based_unqualified`).
///
/// Any timing value not specified as a hard upper bound by FashionStar vendor documentation is a
/// configurable field here with a clear "measure on hardware" note.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HalfDuplexProfile {
    /// Override for adapter TX FIFO + RS-485 DE/RE turnaround allowance.
    /// `None` uses the transport's configured `tx_fifo_allowance` (e.g. 100 us generic, 700 us+ for
    /// SC16IS752). Measure on hardware for the target USB-UART / RS-485 adapter.
    #[serde(default)]
    pub tx_fifo_allowance: Option<Duration>,

    /// Time for bytes already buffered inside the USB-UART / SPI-UART adapter's RX FIFO (e.g. USB
    /// bulk-in polling / FTDI latency timer) to reach the Linux tty input queue.
    /// Measure on hardware (note: unconfigured FTDI adapters default to 16 ms latency).
    #[serde(default = "default_rx_fifo_drain_allowance")]
    pub rx_fifo_drain_allowance: Duration,

    /// Worst-case window from the end of a transmitted query on the wire until any servo reply has
    /// finished on the wire (servo processing turnaround + reply serialization).
    /// Vendor docs do not publish a worst-case turnaround bound — measure on hardware.
    #[serde(default = "default_reply_wire_window")]
    pub reply_wire_window: Duration,

    /// Idle-line quiet duration required for a FashionStar servo's UART parser to discard a
    /// truncated or corrupted request prefix and return to header-hunt state.
    /// Vendor docs do not publish an exact parser timeout — measure on hardware.
    #[serde(default = "default_device_parser_reset_quiet")]
    pub device_parser_reset_quiet: Duration,

    /// Minimum quiet guard time after the last observed RX byte before the host drives TX again on
    /// a half-duplex bus. Measure on hardware for the target RS-485 / single-wire TTL transceiver.
    #[serde(default = "default_rx_to_tx_turnaround")]
    pub rx_to_tx_turnaround: Duration,

    /// Whether the half-duplex adapter loops transmitted bytes back into the host RX FIFO.
    /// Verify on hardware (typical for single-wire TTL adapters, false for DE/RE-gated RS-485).
    #[serde(default)]
    pub local_echo: bool,

    /// FashionStar vendor docs treat `CMD_SET_SERVO_ANGLE (0x08)` and `CMD_SET_TORQUE (0x1A)` as
    /// non-replying commands. Set `true` if target firmware sends an ACK — verify on hardware.
    #[serde(default)]
    pub expect_reply_on_set_commands: bool,
}

fn default_rx_fifo_drain_allowance() -> Duration {
    DEFAULT_RX_FIFO_DRAIN_ALLOWANCE
}

fn default_reply_wire_window() -> Duration {
    DEFAULT_REPLY_WIRE_WINDOW
}

fn default_device_parser_reset_quiet() -> Duration {
    DEFAULT_DEVICE_PARSER_RESET_QUIET
}

fn default_rx_to_tx_turnaround() -> Duration {
    DEFAULT_RX_TO_TX_TURNAROUND
}

impl Default for HalfDuplexProfile {
    fn default() -> Self {
        Self {
            tx_fifo_allowance: None,
            rx_fifo_drain_allowance: DEFAULT_RX_FIFO_DRAIN_ALLOWANCE,
            reply_wire_window: DEFAULT_REPLY_WIRE_WINDOW,
            device_parser_reset_quiet: DEFAULT_DEVICE_PARSER_RESET_QUIET,
            rx_to_tx_turnaround: DEFAULT_RX_TO_TX_TURNAROUND,
            local_echo: false,
            expect_reply_on_set_commands: false,
        }
    }
}

impl HalfDuplexProfile {
    /// Conservative `doc_based_unqualified` profile for FashionStar UART/RS-485 buses.
    pub fn fashionstar_unqualified() -> Self {
        Self::default()
    }

    /// Qualification notice string (`doc_based_unqualified`).
    pub const fn qualification(&self) -> &'static str {
        HALF_DUPLEX_QUALIFICATION
    }
}

/// Observable recovery/line state of the half-duplex serial state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HalfDuplexRecoveryState {
    /// Line is clean and not actively running a recovery fence.
    Idle,
    /// A partial write, zero-length write, or write I/O error poisoned the TX line.
    /// No new writes are permitted until destructive recovery completes.
    DirtyPartialTx,
    /// Destructive framing reset (`TCIOFLUSH` + adapter FIFO + device parser quiet + RX drain) is
    /// in progress.
    RecoveringDestructive,
    /// Non-destructive clean-line fence (preserves valid TX framing and torque state) is in
    /// progress.
    RecoveringClean,
}

/// Zero-allocation counters tracking half-duplex serial I/O and recovery behavior.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct HalfDuplexDiagnostics {
    pub tx_ok: u64,
    pub tx_would_block: u64,
    pub tx_short_writes: u64,
    pub tx_errors: u64,
    pub rx_bytes: u64,
    pub rx_errors: u64,
    pub recoveries_started: u64,
    pub recoveries_completed: u64,
    pub destructive_recoveries: u64,
    pub clean_recoveries: u64,
    pub recovery_rx_bytes_discarded: u64,
    pub recovery_extensions: u64,
}

/// Low-level nonblocking OS/test operations backing [`HalfDuplexState`].
pub trait HalfDuplexOps {
    /// Monotonic clock sample for half-duplex wire and quiet-window tracking.
    fn now(&self) -> Instant;
    /// Configured serial baud rate (bits/sec, 8N1).
    fn baud_rate(&self) -> u32;
    /// Base adapter TX FIFO allowance when `HalfDuplexProfile::tx_fifo_allowance` is `None`.
    fn base_tx_fifo_allowance(&self) -> Duration;
    /// Kernel TX output queue occupancy in bytes (`TIOCOUTQ`).
    fn tx_outq_bytes(&self) -> Result<usize, TransportError>;
    /// Kernel RX input queue occupancy in bytes (`FIONREAD` / `TIOCINQ`).
    fn rx_inq_bytes(&self) -> Result<usize, TransportError>;
    /// Single nonblocking read. `Ok(0)` means empty queue (`EAGAIN`); EOF/hangup must return `Err`.
    fn read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, TransportError>;
    /// Single nonblocking write. Returns bytes accepted (`0..=buf.len()`), or `WouldBlock` /
    /// `NoBufferSpace` when 0 bytes were accepted due to queue backpressure.
    fn write_nonblocking(&mut self, buf: &[u8]) -> Result<usize, TransportError>;
    /// Discard kernel RX input buffer only (`tcflush(TCIFLUSH)`). Must preserve TX framing.
    fn flush_input(&mut self) -> Result<(), TransportError>;
    /// Discard both kernel TX and RX buffers (`tcflush(TCIOFLUSH)`). Used ONLY for destructive
    /// recovery after partial TX / TX error.
    fn flush_both(&mut self) -> Result<(), TransportError>;
}

#[derive(Debug, Clone, Copy)]
struct ActiveRecovery {
    destructive: bool,
    flushed_tx_rx: bool,
    quiet_until: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ExpectedReply {
    None,
    Single { cmd: u8, id: u8, total_len: usize },
    UnknownWindow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ReplyObserved {
    Pending,
    MatchedComplete,
}

/// Passive, allocation-free observer for expected FashionStar single-frame replies.
#[derive(Debug, Clone)]
struct ReplyTracker {
    expected: Option<(u8, u8, usize)>,
    buf: [u8; REPLY_OBS_CAPACITY],
    len: usize,
}

impl ReplyTracker {
    fn new() -> Self {
        Self {
            expected: None,
            buf: [0; REPLY_OBS_CAPACITY],
            len: 0,
        }
    }

    fn clear(&mut self) {
        self.expected = None;
        self.len = 0;
    }

    fn expect_single(&mut self, cmd: u8, id: u8, total_len: usize) {
        self.expected = Some((cmd, id, total_len));
        self.len = 0;
    }

    fn observe(&mut self, bytes: &[u8]) -> ReplyObserved {
        let Some((exp_cmd, exp_id, exp_total)) = self.expected else {
            return ReplyObserved::Pending;
        };
        for &b in bytes {
            if self.len == REPLY_OBS_CAPACITY {
                self.consume(1);
            }
            self.buf[self.len] = b;
            self.len += 1;
            if self.try_parse(exp_cmd, exp_id, exp_total) {
                self.clear();
                return ReplyObserved::MatchedComplete;
            }
        }
        ReplyObserved::Pending
    }

    fn try_parse(&mut self, exp_cmd: u8, exp_id: u8, exp_total: usize) -> bool {
        loop {
            if self.len < 2 {
                return false;
            }
            let header = [self.buf[0], self.buf[1]];
            if header != wire::FASHIONSTAR_REQUEST_HEADER
                && header != wire::FASHIONSTAR_RESPONSE_HEADER
            {
                self.consume(1);
                continue;
            }
            if self.len < 4 {
                return false;
            }
            let length = self.buf[3];
            let total = 5 + usize::from(length);
            if length == 0 || total > REPLY_OBS_CAPACITY {
                self.consume(1);
                continue;
            }
            if self.len < total {
                return false;
            }
            let cmd = self.buf[2];
            let id = self.buf[4];
            let cs = wire::calculate_checksum(header, cmd, length, id, &self.buf[5..total - 1]);
            if cs != self.buf[total - 1] {
                self.consume(1);
                continue;
            }
            let matched = header == wire::FASHIONSTAR_RESPONSE_HEADER
                && cmd == exp_cmd
                && id == exp_id
                && total == exp_total;
            self.consume(total);
            if matched {
                return true;
            }
        }
    }

    fn consume(&mut self, count: usize) {
        self.buf.copy_within(count..self.len, 0);
        self.len -= count;
    }
}

/// Allocation-free half-duplex serial I/O and recovery state machine.
#[derive(Debug, Clone)]
pub struct HalfDuplexState {
    profile: HalfDuplexProfile,
    tx_dirty: bool,
    recovery: Option<ActiveRecovery>,
    tx_wire_end_at: Option<Instant>,
    reply_busy_until: Option<Instant>,
    last_rx_at: Option<Instant>,
    reply_tracker: ReplyTracker,
    diagnostics: HalfDuplexDiagnostics,
}

impl HalfDuplexState {
    pub fn new(profile: HalfDuplexProfile) -> Self {
        Self {
            profile,
            tx_dirty: false,
            recovery: None,
            tx_wire_end_at: None,
            reply_busy_until: None,
            last_rx_at: None,
            reply_tracker: ReplyTracker::new(),
            diagnostics: HalfDuplexDiagnostics::default(),
        }
    }

    pub fn profile(&self) -> &HalfDuplexProfile {
        &self.profile
    }

    pub fn set_profile(&mut self, profile: HalfDuplexProfile) {
        self.profile = profile;
    }

    pub fn diagnostics(&self) -> HalfDuplexDiagnostics {
        self.diagnostics
    }

    pub fn recovery_state(&self) -> HalfDuplexRecoveryState {
        match self.recovery {
            Some(rec) if rec.destructive => HalfDuplexRecoveryState::RecoveringDestructive,
            Some(_) => HalfDuplexRecoveryState::RecoveringClean,
            None if self.tx_dirty => HalfDuplexRecoveryState::DirtyPartialTx,
            None => HalfDuplexRecoveryState::Idle,
        }
    }

    /// True if a partial write or write I/O error has latched destructive recovery.
    pub fn is_tx_dirty(&self) -> bool {
        self.tx_dirty
    }

    fn effective_tx_fifo_allowance(&self, ops: &impl HalfDuplexOps) -> Duration {
        self.profile
            .tx_fifo_allowance
            .unwrap_or_else(|| ops.base_tx_fifo_allowance())
    }

    fn classify_packet(&self, packet: &[u8]) -> ExpectedReply {
        if packet.len() < 6 || packet[..2] != wire::FASHIONSTAR_REQUEST_HEADER {
            return ExpectedReply::UnknownWindow;
        }
        let cmd = packet[2];
        let length = packet[3];
        if length == 0 || packet.len() != 5 + usize::from(length) {
            return ExpectedReply::UnknownWindow;
        }
        let id = packet[4];
        match cmd {
            wire::CMD_SET_SERVO_ANGLE | wire::CMD_SET_TORQUE => {
                if self.profile.expect_reply_on_set_commands {
                    ExpectedReply::UnknownWindow
                } else {
                    ExpectedReply::None
                }
            }
            wire::CMD_PING => ExpectedReply::Single {
                cmd,
                id,
                total_len: 6,
            },
            wire::CMD_QUERY_SERVO_ANGLE | wire::CMD_QUERY_RAW_MAGNETIC => ExpectedReply::Single {
                cmd,
                id,
                total_len: 8,
            },
            wire::CMD_QUERY_STATUS => ExpectedReply::Single {
                cmd,
                id,
                total_len: 12,
            },
            _ => ExpectedReply::UnknownWindow,
        }
    }

    fn latch_tx_dirty(&mut self, at: Instant, wire_bytes: usize, ops: &impl HalfDuplexOps) {
        self.tx_dirty = true;
        self.recovery = None;
        self.reply_tracker.clear();
        let wire_end = at
            + serial_wire_time(wire_bytes, ops.baud_rate())
            + self.effective_tx_fifo_allowance(ops);
        self.tx_wire_end_at = Some(self.tx_wire_end_at.map_or(wire_end, |prev| prev.max(wire_end)));
        let reply_end = wire_end + self.profile.reply_wire_window;
        self.reply_busy_until = Some(
            self.reply_busy_until
                .map_or(reply_end, |prev| prev.max(reply_end)),
        );
    }

    fn destructive_quiet_extension(&self) -> Duration {
        self.profile
            .device_parser_reset_quiet
            .saturating_add(self.profile.rx_fifo_drain_allowance)
    }

    fn clean_quiet_extension(&self) -> Duration {
        self.profile
            .reply_wire_window
            .max(self.profile.rx_fifo_drain_allowance)
            .max(self.profile.rx_to_tx_turnaround)
    }

    fn initial_destructive_deadline(&self, now: Instant, ops: &impl HalfDuplexOps) -> Instant {
        let tx_fifo = self.effective_tx_fifo_allowance(ops);
        let wire_anchor = self
            .tx_wire_end_at
            .map_or(now + tx_fifo, |end| end.max(now + tx_fifo));
        let mut deadline = wire_anchor + self.destructive_quiet_extension();
        if let Some(reply_end) = self.reply_busy_until {
            deadline = deadline.max(reply_end + self.profile.rx_fifo_drain_allowance);
        }
        if let Some(rx_at) = self.last_rx_at {
            deadline = deadline.max(rx_at + self.destructive_quiet_extension());
        }
        deadline
    }

    fn initial_clean_deadline(&self, now: Instant) -> Instant {
        let mut deadline = now;
        if let Some(tx_end) = self.tx_wire_end_at {
            deadline = deadline.max(tx_end + self.profile.rx_fifo_drain_allowance);
        }
        if let Some(reply_end) = self.reply_busy_until {
            deadline = deadline.max(reply_end + self.profile.rx_fifo_drain_allowance);
        }
        if let Some(rx_at) = self.last_rx_at {
            deadline = deadline.max(
                rx_at
                    + self
                        .profile
                        .rx_fifo_drain_allowance
                        .max(self.profile.rx_to_tx_turnaround),
            );
        }
        deadline
    }

    /// Single-attempt nonblocking read primitive.
    ///
    /// Returns `Ok(0)` when the receive queue is empty (`EAGAIN`). Hard OS errors and EOF/hangup
    /// are returned as `Err` (never disguised as an empty queue).
    pub fn read(
        &mut self,
        ops: &mut impl HalfDuplexOps,
        out: &mut [u8],
    ) -> Result<usize, TransportError> {
        if out.is_empty() {
            return Ok(0);
        }
        match ops.read_nonblocking(out) {
            Ok(0) | Err(TransportError::WouldBlock) => Ok(0),
            Ok(n) if n > out.len() => {
                self.diagnostics.rx_errors += 1;
                Err(TransportError::Protocol(
                    "bounded serial read returned length exceeding buffer".into(),
                ))
            }
            Ok(n) => {
                let now = ops.now();
                self.last_rx_at = Some(now);
                self.diagnostics.rx_bytes += n as u64;
                if let Some(rec) = &mut self.recovery {
                    let ext = if rec.destructive {
                        self.profile
                            .device_parser_reset_quiet
                            .saturating_add(self.profile.rx_fifo_drain_allowance)
                    } else {
                        self.profile
                            .reply_wire_window
                            .max(self.profile.rx_fifo_drain_allowance)
                            .max(self.profile.rx_to_tx_turnaround)
                    };
                    rec.quiet_until = rec.quiet_until.max(now + ext);
                    self.diagnostics.recovery_extensions += 1;
                } else if self.reply_tracker.observe(&out[..n]) == ReplyObserved::MatchedComplete {
                    // Receiving the matching valid response proves the query already exited the
                    // adapter TX FIFO and wire; only `TIOCOUTQ == 0` and `rx_to_tx_turnaround`
                    // remain before the next TX.
                    self.tx_wire_end_at = None;
                    self.reply_busy_until = None;
                }
                Ok(n)
            }
            Err(err) => {
                self.diagnostics.rx_errors += 1;
                Err(err)
            }
        }
    }

    /// Single-attempt nonblocking half-duplex write primitive.
    ///
    /// Admits a write only when the line is clean (no unrecovered partial TX), `TIOCOUTQ == 0`,
    /// previous TX wire + adapter FIFO time has elapsed, no previous reply can still be on the
    /// wire, and the RX-to-TX turnaround guard has elapsed.
    ///
    /// Partial writes (`0 < written < packet.len()`), zero-byte writes, and hard write OS errors
    /// fail closed by latching [`HalfDuplexRecoveryState::DirtyPartialTx`].
    pub fn write(
        &mut self,
        ops: &mut impl HalfDuplexOps,
        packet: &[u8],
    ) -> Result<usize, TransportError> {
        if packet.is_empty() {
            return Ok(0);
        }
        if self.tx_dirty {
            return Err(TransportError::Protocol(
                "half-duplex serial line requires destructive recovery after partial I/O".into(),
            ));
        }

        let now = ops.now();
        let outq = ops.tx_outq_bytes()?;
        if outq > 0 {
            let drain_end = now
                + serial_wire_time(outq, ops.baud_rate())
                + self.effective_tx_fifo_allowance(ops);
            self.tx_wire_end_at = Some(
                self.tx_wire_end_at
                    .map_or(drain_end, |prev| prev.max(drain_end)),
            );
            self.diagnostics.tx_would_block += 1;
            return Err(TransportError::WouldBlock);
        }

        if self.tx_wire_end_at.is_some_and(|until| now < until)
            || self.reply_busy_until.is_some_and(|until| now < until)
            || self
                .last_rx_at
                .is_some_and(|at| now < at + self.profile.rx_to_tx_turnaround)
        {
            self.diagnostics.tx_would_block += 1;
            return Err(TransportError::WouldBlock);
        }

        match ops.write_nonblocking(packet) {
            Ok(n) if n == packet.len() => {
                let after = ops.now();
                // A clean line stays valid if a previous clean fence was abandoned by new output.
                self.recovery = None;
                let wire_end = after
                    + serial_wire_time(packet.len(), ops.baud_rate())
                    + self.effective_tx_fifo_allowance(ops);
                self.tx_wire_end_at = Some(wire_end);
                match self.classify_packet(packet) {
                    ExpectedReply::None => {
                        self.reply_busy_until = None;
                        self.reply_tracker.clear();
                    }
                    ExpectedReply::Single { cmd, id, total_len } => {
                        self.reply_busy_until = Some(wire_end + self.profile.reply_wire_window);
                        self.reply_tracker.expect_single(cmd, id, total_len);
                    }
                    ExpectedReply::UnknownWindow => {
                        self.reply_busy_until = Some(wire_end + self.profile.reply_wire_window);
                        self.reply_tracker.clear();
                    }
                }
                self.diagnostics.tx_ok += 1;
                Ok(n)
            }
            Ok(0) => {
                let after = ops.now();
                self.latch_tx_dirty(after, packet.len(), ops);
                self.diagnostics.tx_short_writes += 1;
                Err(TransportError::Io(std::io::Error::new(
                    std::io::ErrorKind::WriteZero,
                    "half-duplex serial write accepted 0 bytes",
                )))
            }
            Ok(written) if written < packet.len() => {
                let after = ops.now();
                self.latch_tx_dirty(after, written, ops);
                self.diagnostics.tx_short_writes += 1;
                Ok(written)
            }
            Ok(_) => {
                let after = ops.now();
                self.latch_tx_dirty(after, packet.len(), ops);
                self.diagnostics.tx_errors += 1;
                Err(TransportError::Protocol(
                    "half-duplex serial write returned length exceeding packet".into(),
                ))
            }
            Err(e @ (TransportError::WouldBlock | TransportError::NoBufferSpace)) => {
                self.diagnostics.tx_would_block += 1;
                Err(e)
            }
            Err(err) => {
                let after = ops.now();
                self.latch_tx_dirty(after, packet.len(), ops);
                self.diagnostics.tx_errors += 1;
                Err(err)
            }
        }
    }

    /// Nonblocking half-duplex recovery (adapter FIFO + device parser).
    ///
    /// - When `tx_dirty` is true (after partial TX or TX OS error), performs destructive recovery:
    ///   flushes both kernel TX and RX (`TCIOFLUSH`), waits for `TIOCOUTQ == 0`, adapter TX FIFO
    ///   drain, `device_parser_reset_quiet`, and `rx_fifo_drain_allowance` while nonblockingly
    ///   draining any late RX bytes.
    /// - When `tx_dirty` is false (clean TX line after motion or before reusing a query ID),
    ///   performs a non-destructive fence that **never** calls `TCOFLUSH`, preserving valid TX
    ///   framing and torque state even if it returns `Ok(false)` or `Err`.
    /// - Returns `Ok(true)` only after the required quiet window has elapsed, `TIOCOUTQ == 0`,
    ///   a nonblocking RX drain reached empty (`Ok(0)`), `FIONREAD == 0`, and `TCIFLUSH` succeeded.
    pub fn recover(&mut self, ops: &mut impl HalfDuplexOps) -> Result<bool, TransportError> {
        let now = ops.now();
        let mut rec = match self.recovery {
            Some(existing) if !self.tx_dirty || existing.destructive => existing,
            _ if self.tx_dirty => {
                self.diagnostics.recoveries_started += 1;
                self.diagnostics.destructive_recoveries += 1;
                ActiveRecovery {
                    destructive: true,
                    flushed_tx_rx: false,
                    quiet_until: self.initial_destructive_deadline(now, ops),
                }
            }
            _ => {
                self.diagnostics.recoveries_started += 1;
                self.diagnostics.clean_recoveries += 1;
                ActiveRecovery {
                    destructive: false,
                    flushed_tx_rx: true,
                    quiet_until: self.initial_clean_deadline(now),
                }
            }
        };

        if rec.destructive && !rec.flushed_tx_rx {
            self.recovery = Some(rec);
            ops.flush_both()?;
            let flushed_at = ops.now();
            rec.flushed_tx_rx = true;
            rec.quiet_until = rec
                .quiet_until
                .max(self.initial_destructive_deadline(flushed_at, ops));
            self.recovery = Some(rec);
        } else {
            self.recovery = Some(rec);
        }

        let outq = ops.tx_outq_bytes()?;
        if outq > 0 {
            let now_outq = ops.now();
            let drain_end = now_outq
                + serial_wire_time(outq, ops.baud_rate())
                + self.effective_tx_fifo_allowance(ops);
            self.tx_wire_end_at = Some(
                self.tx_wire_end_at
                    .map_or(drain_end, |prev| prev.max(drain_end)),
            );
            let extra = if rec.destructive {
                self.destructive_quiet_extension()
            } else {
                self.clean_quiet_extension()
            };
            rec.quiet_until = rec.quiet_until.max(drain_end + extra);
            self.recovery = Some(rec);
            let _ = self.drain_recovery_rx(ops, &mut rec)?;
            self.recovery = Some(rec);
            return Ok(false);
        }

        let (saw_bytes, saw_empty) = self.drain_recovery_rx(ops, &mut rec)?;
        self.recovery = Some(rec);
        if saw_bytes || !saw_empty {
            return Ok(false);
        }

        if ops.now() < rec.quiet_until {
            return Ok(false);
        }

        // Re-verify kernel TX and RX queues after the quiet window before certifying recovery.
        let outq_after = ops.tx_outq_bytes()?;
        let inq_after = ops.rx_inq_bytes()?;
        if outq_after > 0 || inq_after > 0 {
            let now_recheck = ops.now();
            let extra = if rec.destructive {
                self.destructive_quiet_extension()
            } else {
                self.clean_quiet_extension()
            };
            let base = if outq_after > 0 {
                now_recheck
                    + serial_wire_time(outq_after, ops.baud_rate())
                    + self.effective_tx_fifo_allowance(ops)
            } else {
                now_recheck
            };
            rec.quiet_until = rec.quiet_until.max(base + extra);
            self.diagnostics.recovery_extensions += 1;
            self.recovery = Some(rec);
            return Ok(false);
        }

        // Input-only flush so a clean line's TX path is never disturbed.
        ops.flush_input()?;

        self.tx_dirty = false;
        self.recovery = None;
        self.reply_busy_until = None;
        self.reply_tracker.clear();
        self.diagnostics.recoveries_completed += 1;
        Ok(true)
    }

    fn drain_recovery_rx(
        &mut self,
        ops: &mut impl HalfDuplexOps,
        rec: &mut ActiveRecovery,
    ) -> Result<(bool, bool), TransportError> {
        let mut scratch = [0u8; 64];
        let mut saw_bytes = false;
        let mut saw_empty = false;
        for _ in 0..MAX_RECOVERY_DRAIN_READS {
            match ops.read_nonblocking(&mut scratch) {
                Ok(0) | Err(TransportError::WouldBlock) => {
                    saw_empty = true;
                    break;
                }
                Ok(n) if n > scratch.len() => {
                    self.diagnostics.rx_errors += 1;
                    return Err(TransportError::Protocol(
                        "recovery serial read returned length exceeding buffer".into(),
                    ));
                }
                Ok(n) => {
                    saw_bytes = true;
                    self.diagnostics.recovery_rx_bytes_discarded += n as u64;
                    let rx_now = ops.now();
                    self.last_rx_at = Some(rx_now);
                    let ext = if rec.destructive {
                        self.destructive_quiet_extension()
                    } else {
                        self.clean_quiet_extension()
                    };
                    rec.quiet_until = rec.quiet_until.max(rx_now + ext);
                    self.diagnostics.recovery_extensions += 1;
                }
                Err(err) => {
                    self.diagnostics.rx_errors += 1;
                    return Err(err);
                }
            }
        }
        Ok((saw_bytes, saw_empty))
    }
}
