//! Bounded read-only Ping discovery and optional profile-configured model check for FashionStar
//! bus servos (`doc_based_unqualified`).
//!
//! Never transmits motion, torque, or reset commands. Refuses to run during an active RT release
//! or while E-stop / abort is active.

use std::time::{Duration, Instant};

use super::*;
use crate::protocol::fashionstar::{
    self, FashionStarDiscoveredServo, FashionStarDiscoveryOptions, FashionStarDiscoveryReport,
    FashionStarModelCheckConfig, ModelCheckOutcome, MAX_SERVO_ID, QUALIFICATION_STATUS,
};

const DISCOVERY_RX_BUF_CAP: usize = 261;
const DISCOVERY_MAX_READS_PER_STEP: usize = 8;

enum DiscoveryRxEvent {
    Matched { content: Vec<u8>, at: Instant },
    Drained,
    BudgetExhausted,
}

struct DiscoveryParser {
    buf: [u8; DISCOVERY_RX_BUF_CAP],
    len: usize,
    rx_packets: u16,
    max_rx_packets: u16,
    stale_or_corrupt: u16,
}

impl DiscoveryParser {
    fn new(max_rx_packets: u16) -> Self {
        Self {
            buf: [0; DISCOVERY_RX_BUF_CAP],
            len: 0,
            rx_packets: 0,
            max_rx_packets,
            stale_or_corrupt: 0,
        }
    }

    fn clear(&mut self) {
        self.len = 0;
    }

    fn consume(&mut self, n: usize) {
        self.buf.copy_within(n..self.len, 0);
        self.len -= n;
    }

    /// Parse buffered bytes for an optional expected reply `(cmd, id, exact_content_len)`.
    /// Local echoes (`[0x12, 0x4C]`) are silently skipped; corrupt bytes or unexpected/stale
    /// responses are discarded and counted.
    fn parse_step(
        &mut self,
        expected: Option<(u8, u8, Option<usize>)>,
        now: Instant,
        valid_window: Option<(Instant, Instant)>,
        diagnostics: &mut fashionstar::FashionStarDiagnostics,
    ) -> Option<Result<Vec<u8>, ()>> {
        if self.rx_packets >= self.max_rx_packets {
            return None;
        }
        let buf = &self.buf[..self.len];
        if buf.len() < 2 {
            return None;
        }
        let header = [buf[0], buf[1]];
        if header != fashionstar::FASHIONSTAR_REQUEST_HEADER
            && header != fashionstar::FASHIONSTAR_RESPONSE_HEADER
        {
            self.consume(1);
            self.stale_or_corrupt = self.stale_or_corrupt.saturating_add(1);
            diagnostics.framing_noise_bytes += 1;
            return Some(Err(()));
        }
        if buf.len() < 4 {
            return None;
        }
        let length = buf[3];
        let size = 5 + usize::from(length);
        if length == 0 || size > DISCOVERY_RX_BUF_CAP {
            self.consume(1);
            self.stale_or_corrupt = self.stale_or_corrupt.saturating_add(1);
            diagnostics.checksum_errors += 1;
            return Some(Err(()));
        }
        if buf.len() < size {
            return None;
        }
        self.rx_packets = self.rx_packets.saturating_add(1);
        let cmd = buf[2];
        let id = buf[4];
        let cs = fashionstar::calculate_checksum(header, cmd, length, id, &buf[5..size - 1]);
        if cs != buf[size - 1] {
            self.consume(1);
            self.stale_or_corrupt = self.stale_or_corrupt.saturating_add(1);
            diagnostics.checksum_errors += 1;
            return Some(Err(()));
        }

        if header == fashionstar::FASHIONSTAR_REQUEST_HEADER {
            // Local TX echo on single-wire half-duplex bus.
            self.consume(size);
            return Some(Err(()));
        }

        let content_len = usize::from(length) - 1;
        let is_match = expected.is_some_and(|(exp_cmd, exp_id, exp_len)| {
            let in_window = valid_window
                .is_none_or(|(tx_at, deadline)| now >= tx_at && now < deadline);
            in_window
                && cmd == exp_cmd
                && id == exp_id
                && exp_len.is_none_or(|l| l == content_len)
        });
        if is_match {
            let content = self.buf[5..size - 1].to_vec();
            self.consume(size);
            Some(Ok(content))
        } else {
            self.consume(size);
            self.stale_or_corrupt = self.stale_or_corrupt.saturating_add(1);
            diagnostics.stale_or_unexpected_replies += 1;
            Some(Err(()))
        }
    }
}

impl<T: Transport> FashionStarArmDriver<T> {
    /// Bounded read-only Ping (`CMD_PING = 0x01`) discovery and optional profile-configured model
    /// check across `options.candidate_ids`.
    ///
    /// Runs off-RT using the installed half-duplex bounded serial primitives. Rejects delayed
    /// same-shape replies, local TX echoes, and corrupt frames. Never transmits torque, angle, or
    /// reset commands.
    pub fn discover_servos(
        &mut self,
        options: &FashionStarDiscoveryOptions,
    ) -> Result<FashionStarDiscoveryReport, ArmDriverError> {
        if self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic(
                "FashionStar discovery is not permitted during an active RT release",
            ));
        }
        if !self.rt_available() {
            return Err(ArmDriverError::ProtocolStatic(
                "FashionStar bounded serial I/O is not installed",
            ));
        }
        self.strict_stop_check(None)?;
        validate_discovery_options(options)?;

        let effective_model_check = options
            .model_check
            .as_ref()
            .or(self.model_check.as_ref())
            .cloned();
        if let Some(mc) = &effective_model_check {
            mc.validate()
                .map_err(|e| ArmDriverError::Protocol(e.to_string()))?;
        }

        let total_deadline = self.now() + options.total_timeout;
        let mut parser = DiscoveryParser::new(options.max_rx_packets);
        let mut tx_sent: u16 = 0;
        let mut servos = Vec::with_capacity(options.candidate_ids.len());
        let mut probed_ids = Vec::with_capacity(options.candidate_ids.len());
        let mut complete = true;
        let mut need_fence = self.rt.partial_write
            || self.rt.pending_query.is_some()
            || self.rt.input_len > 0
            || self.rt.angle_issued != 0
            || self.rt.status_issued != 0;

        // Drain any pre-existing stray RX bytes before starting discovery; fence if anything was
        // sitting in the FIFO so delayed replies cannot match the first Ping.
        if self.discovery_drain_idle(&mut parser, total_deadline)? {
            need_fence = true;
        }

        for &id in &options.candidate_ids {
            self.strict_stop_check(None)?;
            if self.now() >= total_deadline || parser.rx_packets >= parser.max_rx_packets {
                complete = false;
                break;
            }
            if need_fence {
                if !self.discovery_run_fence(&mut parser, total_deadline)? {
                    complete = false;
                    break;
                }
                need_fence = false;
            }
            probed_ids.push(id);

            let ping_pkt = fashionstar::build_ping(id);
            let Some(tx_at) = self.discovery_send_frame(&ping_pkt, total_deadline)? else {
                complete = false;
                break;
            };
            tx_sent = tx_sent.saturating_add(1);
            let ping_deadline = (tx_at + options.per_id_timeout).min(total_deadline);
            let ping_event = self.discovery_wait_reply(
                &mut parser,
                (fashionstar::CMD_PING, id, Some(0)),
                tx_at,
                ping_deadline,
            )?;

            let (ping_responded, ping_rtt_us) = match ping_event {
                DiscoveryRxEvent::Matched { at, .. } => (
                    true,
                    Some(at.saturating_duration_since(tx_at).as_micros().min(u128::from(u64::MAX)) as u64),
                ),
                DiscoveryRxEvent::Drained => {
                    self.diagnostics.query_timeouts += 1;
                    self.poison_line(self.now());
                    need_fence = true;
                    (false, None)
                }
                DiscoveryRxEvent::BudgetExhausted => {
                    self.poison_line(self.now());
                    complete = false;
                    (false, None)
                }
            };

            let model_check = if !ping_responded {
                ModelCheckOutcome::SkippedNoPing
            } else if let Some(mc) = &effective_model_check {
                match self.discovery_run_model_check(
                    id,
                    mc,
                    options.per_id_timeout,
                    total_deadline,
                    &mut parser,
                    &mut tx_sent,
                    &mut need_fence,
                )? {
                    Some(outcome) => outcome,
                    None => {
                        complete = false;
                        ModelCheckOutcome::NoReply
                    }
                }
            } else {
                ModelCheckOutcome::UnconfiguredMeasureOnHardware
            };

            servos.push(FashionStarDiscoveredServo {
                id,
                configured_axis: self.servo_ids.iter().position(|&cfg_id| cfg_id == id),
                ping_responded,
                model_check,
                ping_rtt_us,
            });
            if !complete {
                break;
            }
        }

        // Keep RT parser state clean after off-RT discovery.
        self.rt.input_len = 0;
        self.rt.pending_query = None;

        let missing_configured_ids: Vec<u8> = self
            .servo_ids
            .iter()
            .copied()
            .filter(|&cfg_id| {
                !servos
                    .iter()
                    .any(|s| s.id == cfg_id && s.ping_responded)
            })
            .collect();
        let unexpected_responding_ids: Vec<u8> = servos
            .iter()
            .filter(|s| s.ping_responded && s.configured_axis.is_none())
            .map(|s| s.id)
            .collect();
        let model_mismatches: Vec<u8> = servos
            .iter()
            .filter(|s| matches!(s.model_check, ModelCheckOutcome::Mismatch { .. }))
            .map(|s| s.id)
            .collect();
        let configured_all_present = missing_configured_ids.is_empty();

        Ok(FashionStarDiscoveryReport {
            qualification: QUALIFICATION_STATUS,
            probed_ids,
            servos,
            configured_all_present,
            missing_configured_ids,
            unexpected_responding_ids,
            model_mismatches,
            complete,
            tx_sent,
            rx_packets: parser.rx_packets,
            stale_or_corrupt_discarded: parser.stale_or_corrupt,
        })
    }

    /// Bounded read-only verification of every configured servo ID (Ping + optional profile
    /// model check), failing closed on missing servos or model mismatch (mirroring Feetech
    /// commissioning model verification).
    pub fn verify_configured_servos(
        &mut self,
        total_timeout: Duration,
        per_id_timeout: Duration,
    ) -> Result<FashionStarDiscoveryReport, ArmDriverError> {
        let options = FashionStarDiscoveryOptions {
            candidate_ids: self.servo_ids.clone(),
            total_timeout,
            per_id_timeout,
            max_rx_packets: ((self.servo_ids.len() * 8).max(16)).min(usize::from(u16::MAX)) as u16,
            model_check: None,
        };
        let report = self.discover_servos(&options)?;
        if !report.complete {
            return Err(ArmDriverError::Protocol(
                "FashionStar servo verification did not complete within deadline/RX budget".into(),
            ));
        }
        if !report.missing_configured_ids.is_empty() {
            return Err(ArmDriverError::Protocol(format!(
                "FashionStar configured servo IDs did not respond to Ping: {:?}",
                report.missing_configured_ids
            )));
        }
        if !report.model_mismatches.is_empty() {
            return Err(ArmDriverError::Protocol(format!(
                "FashionStar servo model check mismatch on IDs: {:?}",
                report.model_mismatches
            )));
        }
        if let Some(failed) = report
            .servos
            .iter()
            .find(|s| matches!(s.model_check, ModelCheckOutcome::NoReply))
        {
            return Err(ArmDriverError::Protocol(format!(
                "FashionStar servo ID {} did not answer configured model check",
                failed.id
            )));
        }
        Ok(report)
    }

    #[allow(clippy::too_many_arguments)]
    fn discovery_run_model_check(
        &mut self,
        id: u8,
        mc: &FashionStarModelCheckConfig,
        per_id_timeout: Duration,
        total_deadline: Instant,
        parser: &mut DiscoveryParser,
        tx_sent: &mut u16,
        need_fence: &mut bool,
    ) -> Result<Option<ModelCheckOutcome>, ArmDriverError> {
        if self.now() >= total_deadline || parser.rx_packets >= parser.max_rx_packets {
            return Ok(None);
        }
        if self.discovery_drain_idle(parser, total_deadline)? {
            *need_fence = true;
        }
        if *need_fence {
            if !self.discovery_run_fence(parser, total_deadline)? {
                return Ok(None);
            }
            *need_fence = false;
        }
        let pkt = fashionstar::build_packet(id, mc.cmd_id, &mc.request_payload);
        let Some(tx_at) = self.discovery_send_frame(&pkt, total_deadline)? else {
            return Ok(None);
        };
        *tx_sent = tx_sent.saturating_add(1);
        let mc_deadline = (tx_at + per_id_timeout).min(total_deadline);
        match self.discovery_wait_reply(parser, (mc.cmd_id, id, None), tx_at, mc_deadline)? {
            DiscoveryRxEvent::Matched { content, .. } => {
                if content == mc.expected_response_content {
                    Ok(Some(ModelCheckOutcome::Matched { observed: content }))
                } else {
                    Ok(Some(ModelCheckOutcome::Mismatch {
                        expected: mc.expected_response_content.clone(),
                        observed: content,
                    }))
                }
            }
            DiscoveryRxEvent::Drained => {
                self.diagnostics.query_timeouts += 1;
                self.poison_line(self.now());
                *need_fence = true;
                Ok(Some(ModelCheckOutcome::NoReply))
            }
            DiscoveryRxEvent::BudgetExhausted => {
                self.poison_line(self.now());
                Ok(None)
            }
        }
    }

    fn discovery_drain_idle(
        &mut self,
        parser: &mut DiscoveryParser,
        deadline: Instant,
    ) -> Result<bool, ArmDriverError> {
        let read = self.bounded_io.as_ref().expect("bounded serial").read;
        let mut saw_stray = false;
        for _ in 0..DISCOVERY_MAX_READS_PER_STEP {
            if self.now() >= deadline || parser.rx_packets >= parser.max_rx_packets {
                break;
            }
            let space = DISCOVERY_RX_BUF_CAP.saturating_sub(parser.len);
            if space == 0 {
                parser.clear();
                saw_stray = true;
            }
            let start = parser.len;
            match read(&mut self.transport, &mut parser.buf[start..]) {
                Ok(0) | Err(TransportError::WouldBlock) => break,
                Ok(n) if start + n <= DISCOVERY_RX_BUF_CAP => {
                    parser.len += n;
                    saw_stray = true;
                    let now = self.now();
                    while parser
                        .parse_step(None, now, None, &mut self.diagnostics)
                        .is_some()
                    {}
                }
                Ok(_) => {
                    return Err(ArmDriverError::ProtocolStatic(
                        "invalid bounded UART read length",
                    ));
                }
                Err(err) => return Err(err.into()),
            }
        }
        if parser.len > 0 {
            parser.clear();
            saw_stray = true;
        }
        if saw_stray {
            self.poison_line(self.now());
        }
        Ok(saw_stray)
    }

    fn discovery_run_fence(
        &mut self,
        parser: &mut DiscoveryParser,
        deadline: Instant,
    ) -> Result<bool, ArmDriverError> {
        let recover = self.bounded_io.as_ref().expect("bounded serial").recover;
        while self.now() < deadline {
            self.strict_stop_check(None)?;
            if recover(&mut self.transport)? {
                self.diagnostics.fences_completed += 1;
                self.rt.partial_write = false;
                self.rt.input_len = 0;
                self.rt.pending_query = None;
                self.rt.angle_issued = 0;
                self.rt.status_issued = 0;
                parser.clear();
                return Ok(true);
            }
            self.diagnostics.fences_deferred += 1;
            let rem = deadline.saturating_duration_since(self.now());
            if rem.is_zero() {
                break;
            }
            self.rt_sleep_step(rem.min(Duration::from_millis(1)));
        }
        Ok(false)
    }

    fn discovery_send_frame(
        &mut self,
        packet: &[u8],
        deadline: Instant,
    ) -> Result<Option<Instant>, ArmDriverError> {
        let write = self.bounded_io.as_ref().expect("bounded serial").write;
        while self.now() < deadline {
            self.strict_stop_check(None)?;
            match write(&mut self.transport, packet) {
                Ok(n) if n == packet.len() => return Ok(Some(self.now())),
                Err(TransportError::WouldBlock | TransportError::NoBufferSpace) => {
                    let rem = deadline.saturating_duration_since(self.now());
                    if rem.is_zero() {
                        break;
                    }
                    self.rt_sleep_step(rem.min(Duration::from_millis(1)));
                }
                result => {
                    self.diagnostics.partial_writes += 1;
                    self.rt.partial_write = true;
                    self.rt.input_len = 0;
                    self.rt.pending_query = None;
                    self.poison_line(self.now());
                    return Err(result
                        .err()
                        .unwrap_or(TransportError::WouldBlock)
                        .into());
                }
            }
        }
        Ok(None)
    }

    fn discovery_wait_reply(
        &mut self,
        parser: &mut DiscoveryParser,
        expected: (u8, u8, Option<usize>),
        tx_at: Instant,
        deadline: Instant,
    ) -> Result<DiscoveryRxEvent, ArmDriverError> {
        let read = self.bounded_io.as_ref().expect("bounded serial").read;
        while self.now() < deadline {
            self.strict_stop_check(None)?;
            if parser.rx_packets >= parser.max_rx_packets {
                return Ok(DiscoveryRxEvent::BudgetExhausted);
            }
            let now = self.now();
            while let Some(res) =
                parser.parse_step(Some(expected), now, Some((tx_at, deadline)), &mut self.diagnostics)
            {
                if let Ok(content) = res {
                    return Ok(DiscoveryRxEvent::Matched { content, at: now });
                }
                if parser.rx_packets >= parser.max_rx_packets {
                    return Ok(DiscoveryRxEvent::BudgetExhausted);
                }
            }
            let mut got_bytes = false;
            for _ in 0..DISCOVERY_MAX_READS_PER_STEP {
                if parser.len == DISCOVERY_RX_BUF_CAP {
                    parser.consume(1);
                    parser.stale_or_corrupt = parser.stale_or_corrupt.saturating_add(1);
                    self.diagnostics.framing_noise_bytes += 1;
                }
                let start = parser.len;
                match read(&mut self.transport, &mut parser.buf[start..]) {
                    Ok(0) | Err(TransportError::WouldBlock) => break,
                    Ok(n) if start + n <= DISCOVERY_RX_BUF_CAP => {
                        parser.len += n;
                        got_bytes = true;
                        let rx_now = self.now();
                        while let Some(res) = parser.parse_step(
                            Some(expected),
                            rx_now,
                            Some((tx_at, deadline)),
                            &mut self.diagnostics,
                        ) {
                            if let Ok(content) = res {
                                return Ok(DiscoveryRxEvent::Matched {
                                    content,
                                    at: rx_now,
                                });
                            }
                            if parser.rx_packets >= parser.max_rx_packets {
                                return Ok(DiscoveryRxEvent::BudgetExhausted);
                            }
                        }
                    }
                    Ok(_) => {
                        return Err(ArmDriverError::ProtocolStatic(
                            "invalid bounded UART read length",
                        ));
                    }
                    Err(err) => return Err(err.into()),
                }
            }
            if !got_bytes {
                let rem = deadline.saturating_duration_since(self.now());
                if rem.is_zero() {
                    break;
                }
                self.rt_sleep_step(rem.min(Duration::from_millis(1)));
            }
        }
        Ok(DiscoveryRxEvent::Drained)
    }
}

fn validate_discovery_options(
    options: &FashionStarDiscoveryOptions,
) -> Result<(), ArmDriverError> {
    if options.candidate_ids.is_empty() {
        return Err(ArmDriverError::ProtocolStatic(
            "FashionStar discovery candidate_ids must be non-empty",
        ));
    }
    if options.total_timeout.is_zero() || options.per_id_timeout.is_zero() {
        return Err(ArmDriverError::ProtocolStatic(
            "FashionStar discovery timeouts must be > 0",
        ));
    }
    if options.max_rx_packets == 0 {
        return Err(ArmDriverError::ProtocolStatic(
            "FashionStar discovery max_rx_packets must be > 0",
        ));
    }
    let mut seen = [false; 256];
    for &id in &options.candidate_ids {
        if id > MAX_SERVO_ID {
            return Err(ArmDriverError::Protocol(format!(
                "FashionStar discovery candidate ID 0x{id:02X} is outside valid unicast range 0x00..=0xFD"
            )));
        }
        if seen[usize::from(id)] {
            return Err(ArmDriverError::Protocol(format!(
                "FashionStar discovery duplicate candidate ID 0x{id:02X}"
            )));
        }
        seen[usize::from(id)] = true;
    }
    Ok(())
}
