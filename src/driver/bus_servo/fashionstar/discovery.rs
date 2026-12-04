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

enum ParseOutcome {
    Matched(usize),
    Echo,
    LateOrUnexpectedResponse,
    Corrupt,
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

    /// Parse buffered bytes for an optional expected reply `(cmd, id, exact_content_len)` into
    /// caller-provided stack storage (zero heap allocations).
    /// Replies are matched ONLY inside an explicit `valid_window = Some((tx_at, deadline))` with
    /// `now >= tx_at && now < deadline`. Local echoes (`[0x12, 0x4C]`) are skipped; corrupt bytes
    /// and late/unexpected responses are classified separately.
    fn parse_step_into(
        &mut self,
        expected: Option<(u8, u8, Option<usize>)>,
        now: Instant,
        valid_window: Option<(Instant, Instant)>,
        diagnostics: &mut fashionstar::FashionStarDiagnostics,
        out_content: &mut [u8; 256],
    ) -> Option<ParseOutcome> {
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
            return Some(ParseOutcome::Corrupt);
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
            return Some(ParseOutcome::Corrupt);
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
            return Some(ParseOutcome::Corrupt);
        }

        if header == fashionstar::FASHIONSTAR_REQUEST_HEADER {
            // Local TX echo on single-wire half-duplex bus.
            self.consume(size);
            return Some(ParseOutcome::Echo);
        }

        let content_len = usize::from(length) - 1;
        let is_match = match (expected, valid_window) {
            (Some((exp_cmd, exp_id, exp_len)), Some((tx_at, deadline))) => {
                now >= tx_at
                    && now < deadline
                    && cmd == exp_cmd
                    && id == exp_id
                    && exp_len.is_none_or(|l| l == content_len)
            }
            _ => false,
        };
        if is_match {
            out_content[..content_len].copy_from_slice(&self.buf[5..size - 1]);
            self.consume(size);
            Some(ParseOutcome::Matched(content_len))
        } else {
            self.consume(size);
            self.stale_or_corrupt = self.stale_or_corrupt.saturating_add(1);
            diagnostics.stale_or_unexpected_replies += 1;
            Some(ParseOutcome::LateOrUnexpectedResponse)
        }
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
        let mut out = [0u8; 256];
        self.parse_step_into(expected, now, valid_window, diagnostics, &mut out)
            .map(|res| match res {
                ParseOutcome::Matched(len) => Ok(out[..len].to_vec()),
                ParseOutcome::Echo
                | ParseOutcome::LateOrUnexpectedResponse
                | ParseOutcome::Corrupt => Err(()),
            })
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
        let pkt = fashionstar::build_model_check_request(id, mc);
        let Some(tx_at) = self.discovery_send_frame(&pkt, total_deadline)? else {
            return Ok(None);
        };
        *tx_sent = tx_sent.saturating_add(1);
        let mc_deadline = (tx_at + per_id_timeout).min(total_deadline);
        let exp_len = fashionstar::expected_model_check_response_len(mc.cmd_id);
        match self.discovery_wait_reply(parser, (mc.cmd_id, id, exp_len), tx_at, mc_deadline)? {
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

    fn scan_is_stopped(&self) -> bool {
        self.abort_flag
            .as_ref()
            .is_some_and(|f| f.load(Ordering::SeqCst))
            || self.estop_gate.as_ref().is_some_and(|g| g.pending())
    }

    fn fill_scan_cached_telemetry(&self, axis: usize, slot: &mut MotorScanJointSlot) {
        if let Some(at) = self.last_feedback_instant.get(axis).copied().flatten() {
            if let Some(state) = self.cached_states.get(axis) {
                slot.position_rad = state.position.is_finite().then_some(state.position);
            }
            let age_ms = self
                .since(at)
                .as_millis()
                .min(u128::from(u64::MAX)) as u64;
            slot.feedback_age_ms = Some(age_ms);
        }
        if let Some(sample) =
            self.fresh_status_sample(axis, self.status_poll_config.telemetry_max_age)
        {
            if sample.temperature_c.is_finite() {
                slot.temperature_c = Some(sample.temperature_c);
            }
            if sample.voltage_v.is_finite() && sample.voltage_v >= 0.0 {
                slot.voltage_v = Some(sample.voltage_v);
            }
            if slot.feedback_age_ms.is_none() {
                let age_ms = self
                    .since(sample.received_at)
                    .as_millis()
                    .min(u128::from(u64::MAX)) as u64;
                slot.feedback_age_ms = Some(age_ms);
            }
        }
    }

    fn scan_read_chunk(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        if let Some(io) = self.bounded_io.as_ref() {
            match (io.read)(&mut self.transport, buf) {
                Ok(n) => Ok(n),
                Err(TransportError::WouldBlock) => Ok(0),
                Err(err) => Err(err),
            }
        } else {
            match self.transport.read(buf) {
                Ok(n) => Ok(n),
                Err(TransportError::WouldBlock | TransportError::Timeout) => Ok(0),
                Err(err) => Err(err),
            }
        }
    }

    fn scan_drain_idle(
        &mut self,
        parser: &mut DiscoveryParser,
        deadline: Instant,
    ) -> Result<IdleDrainReport, ()> {
        let mut saw_stray = false;
        let mut saw_response = false;
        let mut quiet_reached = false;
        let mut scratch = [0u8; 256];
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
            match self.scan_read_chunk(&mut parser.buf[start..]) {
                Ok(0) => {
                    quiet_reached = true;
                    break;
                }
                Ok(n) if start + n <= DISCOVERY_RX_BUF_CAP => {
                    parser.len += n;
                    saw_stray = true;
                    let now = self.now();
                    let prev_rx = parser.rx_packets;
                    while let Some(step) = parser.parse_step_into(
                        None,
                        now,
                        None,
                        &mut self.diagnostics,
                        &mut scratch,
                    ) {
                        if matches!(step, ParseOutcome::LateOrUnexpectedResponse) {
                            saw_response = true;
                        }
                    }
                    if self.rt.io.is_some() {
                        let delta = parser.rx_packets.saturating_sub(prev_rx);
                        self.rt.used.rx = self.rt.used.rx.saturating_add(delta);
                    }
                }
                Ok(_) | Err(_) => return Err(()),
            }
        }
        if !quiet_reached || parser.len > 0 {
            parser.clear();
            saw_stray = true;
        }
        if saw_stray {
            self.poison_line(self.now());
        }
        Ok(IdleDrainReport {
            saw_stray,
            saw_response,
            quiet_complete: quiet_reached && parser.len == 0,
        })
    }

    fn scan_drain_quiet_window(
        &mut self,
        parser: &mut DiscoveryParser,
        quiet: Duration,
        deadline: Instant,
    ) -> Result<IdleDrainReport, ()> {
        let quiet_end = self.now() + quiet;
        let (mut saw_stray, mut saw_response) = (false, false);
        loop {
            if parser.rx_packets >= parser.max_rx_packets {
                return Ok(IdleDrainReport { saw_stray, saw_response, quiet_complete: false });
            }
            let before_read = self.now();
            let report = self.scan_drain_idle(parser, deadline)?;
            saw_stray |= report.saw_stray;
            saw_response |= report.saw_response;
            if saw_response {
                return Ok(IdleDrainReport { saw_stray, saw_response: true, quiet_complete: false });
            }
            if report.quiet_complete && before_read >= quiet_end {
                return Ok(IdleDrainReport { saw_stray, saw_response, quiet_complete: true });
            }
            let now = self.now();
            if now >= deadline {
                return Ok(IdleDrainReport { saw_stray, saw_response, quiet_complete: false });
            }
            let rem = quiet_end.min(deadline).saturating_duration_since(now);
            if !rem.is_zero() {
                self.rt_sleep_step(rem.min(Duration::from_millis(1)));
            }
        }
    }

    fn abort_scan_on_io_error(&mut self, snapshot: &mut MotorScanSnapshot, start_axis: usize, dof: usize, is_tx: bool) {
        self.poison_line(self.now());
        if is_tx { snapshot.aborted_on_tx_error = true; } else { snapshot.aborted_on_rx_error = true; }
        let err_tag = if is_tx { "tx_error" } else { "transport_error" };
        for rem in start_axis..dof {
            snapshot.joints[rem].motor_id = Some(u16::from(self.servo_ids[rem]));
            snapshot.joints[rem].torque_state = MotorScanTorqueState::Unknown;
            self.fill_scan_cached_telemetry(rem, &mut snapshot.joints[rem]);
            snapshot.joints[rem].responded = false;
            snapshot.joints[rem].error = Some(err_tag);
        }
    }

    fn scan_run_fence(
        &mut self,
        parser: &mut DiscoveryParser,
        deadline: Instant,
    ) -> Result<bool, TransportError> {
        let Some(recover) = self.bounded_io.as_ref().map(|io| io.recover) else {
            self.transport.clear_input_buffer();
            self.rx_buffer.clear();
            self.rx_timestamps.clear();
            parser.clear();
            return Ok(true);
        };
        while self.now() < deadline {
            if self.scan_is_stopped() {
                return Ok(false);
            }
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

    fn scan_send_frame(
        &mut self,
        packet: &[u8],
        deadline: Instant,
    ) -> Result<ScanSendOutcome, TransportError> {
        if let Some(io) = self.rt.io {
            if self.rt.used.tx.saturating_sub(self.rt.protective_attempts) >= io.tx_remaining {
                return Ok(ScanSendOutcome::TxBudgetExhausted);
            }
            let effective = deadline.min(io.tx_cutoff);
            let write = self.bounded_io.as_ref().expect("bounded serial").write;
            let mut tx_counted = false;
            while self.now() < effective {
                if self.scan_is_stopped() {
                    return Ok(ScanSendOutcome::Stopped);
                }
                if !tx_counted {
                    self.rt.used.tx = self.rt.used.tx.saturating_add(1);
                    tx_counted = true;
                }
                match write(&mut self.transport, packet) {
                    Ok(n) if n == packet.len() => return Ok(ScanSendOutcome::Sent(self.now())),
                    Err(TransportError::WouldBlock | TransportError::NoBufferSpace) => {
                        let rem = effective.saturating_duration_since(self.now());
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
                        return Err(result.err().unwrap_or(TransportError::WouldBlock));
                    }
                }
            }
            return Ok(ScanSendOutcome::Deadline);
        }

        if let Some(write) = self.bounded_io.as_ref().map(|io| io.write) {
            while self.now() < deadline {
                if self.scan_is_stopped() {
                    return Ok(ScanSendOutcome::Stopped);
                }
                match write(&mut self.transport, packet) {
                    Ok(n) if n == packet.len() => return Ok(ScanSendOutcome::Sent(self.now())),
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
                        return Err(result.err().unwrap_or(TransportError::WouldBlock));
                    }
                }
            }
            Ok(ScanSendOutcome::Deadline)
        } else {
            if self.now() >= deadline {
                return Ok(ScanSendOutcome::Deadline);
            }
            if self.scan_is_stopped() {
                return Ok(ScanSendOutcome::Stopped);
            }
            self.transport.write_all(packet)?;
            self.transport.flush()?;
            Ok(ScanSendOutcome::Sent(self.now()))
        }
    }

    fn scan_parse_window(
        &mut self,
        parser: &mut DiscoveryParser,
        expected: (u8, u8, Option<usize>),
        tx_at: Instant,
        rx_now: Instant,
        deadline: Instant,
        matched_len: &mut Option<usize>,
        out_content: &mut [u8; 256],
    ) -> Option<ScanRxEvent> {
        let mut scratch = [0u8; 256];
        loop {
            let prev_rx = parser.rx_packets;
            let dst = if matched_len.is_none() {
                &mut *out_content
            } else {
                &mut scratch
            };
            let Some(res) = parser.parse_step_into(
                Some(expected),
                rx_now,
                Some((tx_at, deadline)),
                &mut self.diagnostics,
                dst,
            ) else {
                break;
            };
            if self.rt.io.is_some() {
                let delta = parser.rx_packets.saturating_sub(prev_rx);
                self.rt.used.rx = self.rt.used.rx.saturating_add(delta);
            }
            match res {
                ParseOutcome::Matched(len) => {
                    if matched_len.is_some() {
                        return Some(ScanRxEvent::Ambiguous);
                    }
                    *matched_len = Some(len);
                }
                ParseOutcome::LateOrUnexpectedResponse => {
                    if rx_now >= deadline && matched_len.is_none() {
                        return Some(ScanRxEvent::Late);
                    }
                    return Some(ScanRxEvent::Ambiguous);
                }
                ParseOutcome::Echo | ParseOutcome::Corrupt => {}
            }
            if parser.rx_packets >= parser.max_rx_packets {
                return Some(ScanRxEvent::BudgetExhausted);
            }
        }
        None
    }

    fn scan_wait_reply_into(
        &mut self,
        parser: &mut DiscoveryParser,
        expected: (u8, u8, Option<usize>),
        tx_at: Instant,
        deadline: Instant,
        out_content: &mut [u8; 256],
    ) -> Result<ScanRxEvent, ()> {
        let mut matched_len: Option<usize> = None;
        let mut quiet_until: Option<Instant> = None;
        const POST_MATCH_QUIET: Duration = Duration::from_micros(500);
        while self.now() < deadline {
            if self.scan_is_stopped() {
                return Ok(ScanRxEvent::Stopped);
            }
            if parser.rx_packets >= parser.max_rx_packets {
                return Ok(ScanRxEvent::BudgetExhausted);
            }
            let now = self.now();
            if let Some(ev) = self.scan_parse_window(
                parser,
                expected,
                tx_at,
                now,
                deadline,
                &mut matched_len,
                out_content,
            ) {
                return Ok(ev);
            }
            if matched_len.is_some() && quiet_until.is_none() {
                quiet_until = Some(now + POST_MATCH_QUIET);
            }
            let mut got_bytes = false;
            for _ in 0..DISCOVERY_MAX_READS_PER_STEP {
                if parser.len == DISCOVERY_RX_BUF_CAP {
                    parser.consume(1);
                    parser.stale_or_corrupt = parser.stale_or_corrupt.saturating_add(1);
                    self.diagnostics.framing_noise_bytes += 1;
                }
                let start = parser.len;
                match self.scan_read_chunk(&mut parser.buf[start..]) {
                    Ok(0) => break,
                    Ok(n) if start + n <= DISCOVERY_RX_BUF_CAP => {
                        parser.len += n;
                        got_bytes = true;
                        let rx_now = self.now();
                        if let Some(ev) = self.scan_parse_window(
                            parser,
                            expected,
                            tx_at,
                            rx_now,
                            deadline,
                            &mut matched_len,
                            out_content,
                        ) {
                            return Ok(ev);
                        }
                        if matched_len.is_some() && quiet_until.is_none() {
                            quiet_until = Some(rx_now + POST_MATCH_QUIET);
                        }
                    }
                    Ok(_) | Err(_) => return Err(()),
                }
            }
            if !got_bytes {
                if self.rt.io.is_some() {
                    self.rt.used.rx_drained = true;
                }
                if let Some(len) = matched_len {
                    let now_after = self.now();
                    let wait_target = quiet_until.unwrap_or(now_after);
                    if parser.len == 0 && now_after >= wait_target {
                        return Ok(ScanRxEvent::Matched { len });
                    }
                    let cap = deadline.min(if parser.len > 0 { deadline } else { wait_target });
                    let rem = cap.saturating_duration_since(now_after);
                    if rem.is_zero() {
                        break;
                    }
                    self.rt_sleep_step(rem.min(Duration::from_millis(1)));
                    continue;
                }
                let rem = deadline.saturating_duration_since(self.now());
                if rem.is_zero() {
                    break;
                }
                self.rt_sleep_step(rem.min(Duration::from_millis(1)));
            }
        }
        if let Some(len) = matched_len {
            if parser.len == 0 && quiet_until.is_some_and(|t| self.now() >= t) {
                return Ok(ScanRxEvent::Matched { len });
            }
            return Ok(if parser.len > 0 { ScanRxEvent::Ambiguous } else { ScanRxEvent::BudgetExhausted });
        }
        Ok(ScanRxEvent::Drained)
    }
}

struct IdleDrainReport {
    saw_stray: bool,
    saw_response: bool,
    quiet_complete: bool,
}

enum ScanSendOutcome {
    Sent(Instant),
    TxBudgetExhausted,
    Deadline,
    Stopped,
}

enum ScanRxEvent {
    Matched { len: usize },
    Drained,
    Ambiguous,
    Late,
    BudgetExhausted,
    Stopped,
}

struct StackModelCheck {
    cmd_id: u8,
    req_payload: [u8; fashionstar::MAX_MODEL_CHECK_PAYLOAD],
    req_len: usize,
    expected: [u8; 256],
    expected_len: usize,
}

impl StackModelCheck {
    fn from_config(mc: &FashionStarModelCheckConfig) -> Option<Self> {
        if fashionstar::validate_model_check_parts(
            mc.cmd_id,
            &mc.request_payload,
            &mc.expected_response_content,
        )
        .is_err()
        {
            return None;
        }
        let mut req_payload = [0u8; fashionstar::MAX_MODEL_CHECK_PAYLOAD];
        req_payload[..mc.request_payload.len()].copy_from_slice(&mc.request_payload);
        let mut expected = [0u8; 256];
        expected[..mc.expected_response_content.len()]
            .copy_from_slice(&mc.expected_response_content);
        Some(Self {
            cmd_id: mc.cmd_id,
            req_payload,
            req_len: mc.request_payload.len(),
            expected,
            expected_len: mc.expected_response_content.len(),
        })
    }
}

impl<T: Transport> CommissioningExt for FashionStarArmDriver<T> {
    fn scan_motor_identities(&mut self, deadline: Instant) -> Result<MotorScanSnapshot, &'static str> {
        if self.is_enabled() || self.has_any_joint_enabled() || self.torque_transition_pending() {
            return Err("MOTOR_SCAN_ARMED");
        }
        let dof = self.servo_ids.len().min(crate::rt_core::mailbox::MAX_DOF);
        let effective_deadline = match self.rt.io {
            Some(io) => deadline.min(io.tx_cutoff),
            None => deadline,
        };
        let mut snapshot = MotorScanSnapshot::new(
            MotorScanVendor::FashionStar,
            MotorScanKind::FashionStarPing,
            dof,
            true,
            false,
            Some("WATCHDOG_RESTORE_UNVERIFIED"),
            Some("FashionStar startup watchdog restore is disabled until hardware verification is complete (doc_based_unqualified)."),
        );

        let max_rx_packets = match self.rt.io {
            Some(io) => io.rx_remaining.saturating_sub(self.rt.used.rx),
            None => ((dof * 8).max(16)).min(usize::from(u16::MAX)) as u16,
        };
        let mut parser = DiscoveryParser::new(max_rx_packets);
        let model_check_configured = self.model_check.is_some();
        snapshot.model_check_required = model_check_configured;
        let stack_model_check = self
            .model_check
            .as_ref()
            .and_then(StackModelCheck::from_config);

        let mut need_fence = self.rt.partial_write
            || self.rt.pending_query.is_some()
            || self.rt.input_len > 0
            || self.rt.angle_issued != 0
            || self.rt.status_issued != 0;

        match self.scan_drain_idle(&mut parser, effective_deadline) {
            Ok(report) => {
                if report.saw_stray {
                    need_fence = true;
                }
                if report.saw_response {
                    // Fail closed: a stale reply sitting on the bus before the first request
                    // makes this scan unclean so enable stays blocked until a clean rescan.
                    snapshot.late_or_ambiguous_reply = true;
                    need_fence = true;
                }
            }
            Err(_) => {
                // Fail closed: hard RX error before any TX aborts the scan with 0 TX.
                self.abort_scan_on_io_error(&mut snapshot, 0, dof, false);
                self.rt.input_len = 0;
                self.rt.pending_query = None;
                return Ok(snapshot);
            }
        }

        const MAX_AXIS_SCAN: Duration = Duration::from_millis(25);
        let mut ping_buf = [0u8; 12];
        let mut mc_buf = [0u8; 6 + fashionstar::MAX_MODEL_CHECK_PAYLOAD];
        let mut reply_buf = [0u8; 256];

        let mut prev_axis_quiet_drained = false;

        for axis in 0..dof {
            let id = self.servo_ids[axis];
            snapshot.joints[axis].motor_id = Some(u16::from(id));
            snapshot.joints[axis].torque_state = MotorScanTorqueState::Unknown;
            self.fill_scan_cached_telemetry(axis, &mut snapshot.joints[axis]);

            if self.scan_is_stopped() {
                snapshot.joints[axis].responded = false;
                snapshot.joints[axis].error = Some("stop_inhibited");
                continue;
            }
            if id > MAX_SERVO_ID {
                snapshot.joints[axis].responded = false;
                snapshot.joints[axis].error = Some("invalid_motor_id");
                continue;
            }
            let now = self.now();
            if now >= effective_deadline {
                snapshot.joints[axis].responded = false;
                snapshot.joints[axis].error = Some("deadline_exceeded");
                continue;
            }
            if parser.rx_packets >= parser.max_rx_packets {
                snapshot.joints[axis].responded = false;
                snapshot.joints[axis].error = Some("rx_budget_exhausted");
                continue;
            }

            let remaining_axes = (dof - axis) as u32;
            let axis_slice =
                effective_deadline.saturating_duration_since(now) / remaining_axes.max(1);
            let axis_deadline = effective_deadline.min(now + axis_slice.min(MAX_AXIS_SCAN));

            // Quiet-drain between axes when the prior axis did not already finish with a quiet drain.
            if axis > 0 && !prev_axis_quiet_drained {
                match self.scan_drain_idle(&mut parser, axis_deadline) {
                    Ok(report) => {
                        if report.saw_stray {
                            need_fence = true;
                        }
                        if report.saw_response {
                            snapshot.late_or_ambiguous_reply = true;
                            need_fence = true;
                        }
                    }
                    Err(_) => {
                        self.abort_scan_on_io_error(&mut snapshot, axis, dof, false);
                        break;
                    }
                }
            }
            prev_axis_quiet_drained = false;

            if need_fence {
                match self.scan_run_fence(&mut parser, axis_deadline) {
                    Ok(true) => need_fence = false,
                    Ok(false) => {
                        snapshot.joints[axis].responded = false;
                        snapshot.joints[axis].error = Some(if self.scan_is_stopped() {
                            "stop_inhibited"
                        } else {
                            "deadline_exceeded"
                        });
                        continue;
                    }
                    Err(_) => {
                        self.abort_scan_on_io_error(&mut snapshot, axis, dof, false);
                        break;
                    }
                }
            }
            parser.clear();

            let ping_pkt = fashionstar::encode_request(&mut ping_buf, id, fashionstar::CMD_PING, &[]);
            let tx_at = match self.scan_send_frame(ping_pkt, axis_deadline) {
                Ok(ScanSendOutcome::Sent(t)) => t,
                Ok(ScanSendOutcome::TxBudgetExhausted) => {
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("tx_budget_exhausted");
                    continue;
                }
                Ok(ScanSendOutcome::Deadline) => {
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("deadline_exceeded");
                    continue;
                }
                Ok(ScanSendOutcome::Stopped) => {
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("stop_inhibited");
                    continue;
                }
                Err(_) => {
                    self.abort_scan_on_io_error(&mut snapshot, axis, dof, true);
                    break;
                }
            };

            let ping_res = self.scan_wait_reply_into(
                &mut parser,
                (fashionstar::CMD_PING, id, Some(0)),
                tx_at,
                axis_deadline,
                &mut reply_buf,
            );
            match ping_res {
                Ok(ScanRxEvent::Matched { .. }) => {
                    snapshot.joints[axis].responded = true;
                }
                Ok(ScanRxEvent::Drained) => {
                    self.diagnostics.query_timeouts += 1;
                    self.poison_line(self.now());
                    need_fence = true;
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("no_reply");
                    continue;
                }
                Ok(ScanRxEvent::Ambiguous) => {
                    self.poison_line(self.now());
                    need_fence = true;
                    snapshot.late_or_ambiguous_reply = true;
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("ambiguous_reply");
                    continue;
                }
                Ok(ScanRxEvent::Late) => {
                    self.poison_line(self.now());
                    need_fence = true;
                    snapshot.late_or_ambiguous_reply = true;
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("late_reply");
                    continue;
                }
                Ok(ScanRxEvent::BudgetExhausted) => {
                    self.poison_line(self.now());
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("rx_budget_exhausted");
                    continue;
                }
                Ok(ScanRxEvent::Stopped) => {
                    snapshot.joints[axis].responded = false;
                    snapshot.joints[axis].error = Some("stop_inhibited");
                    continue;
                }
                Err(_) => {
                    self.abort_scan_on_io_error(&mut snapshot, axis, dof, false);
                    break;
                }
            }

            if !model_check_configured {
                prev_axis_quiet_drained = true;
                continue;
            }
            let Some(mc) = &stack_model_check else {
                snapshot.joints[axis].error = Some("invalid_model_check");
                continue;
            };
            if fashionstar::validate_model_check_parts(
                mc.cmd_id,
                &mc.req_payload[..mc.req_len],
                &mc.expected[..mc.expected_len],
            )
            .is_err()
            {
                snapshot.joints[axis].error = Some("invalid_model_check");
                continue;
            }
            let Some(mc_pkt) = fashionstar::encode_model_check_request_slice(
                &mut mc_buf,
                id,
                mc.cmd_id,
                &mc.req_payload[..mc.req_len],
            ) else {
                snapshot.joints[axis].error = Some("invalid_model_check");
                continue;
            };
            match self.scan_drain_idle(&mut parser, axis_deadline) {
                Ok(report) => {
                    if report.saw_stray {
                        need_fence = true;
                    }
                    if report.saw_response {
                        snapshot.late_or_ambiguous_reply = true;
                        need_fence = true;
                    }
                }
                Err(_) => {
                    self.abort_scan_on_io_error(&mut snapshot, axis, dof, false);
                    break;
                }
            }
            if need_fence {
                match self.scan_run_fence(&mut parser, axis_deadline) {
                    Ok(true) => need_fence = false,
                    Ok(false) => {
                        snapshot.joints[axis].error = Some("deadline_exceeded");
                        continue;
                    }
                    Err(_) => {
                        self.abort_scan_on_io_error(&mut snapshot, axis, dof, false);
                        break;
                    }
                }
            }
            parser.clear();
            let mc_tx_at = match self.scan_send_frame(mc_pkt, axis_deadline) {
                Ok(ScanSendOutcome::Sent(t)) => t,
                Ok(ScanSendOutcome::TxBudgetExhausted) => {
                    snapshot.joints[axis].error = Some("tx_budget_exhausted");
                    continue;
                }
                Ok(ScanSendOutcome::Deadline) => {
                    snapshot.joints[axis].error = Some("deadline_exceeded");
                    continue;
                }
                Ok(ScanSendOutcome::Stopped) => {
                    snapshot.joints[axis].error = Some("stop_inhibited");
                    continue;
                }
                Err(_) => {
                    self.abort_scan_on_io_error(&mut snapshot, axis, dof, true);
                    break;
                }
            };
            match self.scan_wait_reply_into(
                &mut parser,
                (
                    mc.cmd_id,
                    id,
                    fashionstar::expected_model_check_response_len(mc.cmd_id),
                ),
                mc_tx_at,
                axis_deadline,
                &mut reply_buf,
            ) {
                Ok(ScanRxEvent::Matched { len }) => {
                    prev_axis_quiet_drained = true;
                    if reply_buf[..len] == mc.expected[..mc.expected_len] {
                        snapshot.joints[axis].model_name = Some("fashionstar");
                    } else {
                        snapshot.joints[axis].model_name = Some("unknown");
                        snapshot.joints[axis].error = Some("model_mismatch");
                    }
                }
                Ok(ScanRxEvent::Drained) => {
                    self.diagnostics.query_timeouts += 1;
                    self.poison_line(self.now());
                    need_fence = true;
                    snapshot.joints[axis].error = Some("model_check_no_reply");
                }
                Ok(ScanRxEvent::Ambiguous) => {
                    self.poison_line(self.now());
                    need_fence = true;
                    snapshot.late_or_ambiguous_reply = true;
                    snapshot.joints[axis].error = Some("ambiguous_reply");
                }
                Ok(ScanRxEvent::Late) => {
                    self.poison_line(self.now());
                    need_fence = true;
                    snapshot.late_or_ambiguous_reply = true;
                    snapshot.joints[axis].error = Some("late_reply");
                }
                Ok(ScanRxEvent::BudgetExhausted) => {
                    self.poison_line(self.now());
                    snapshot.joints[axis].error = Some("rx_budget_exhausted");
                }
                Ok(ScanRxEvent::Stopped) => {
                    snapshot.joints[axis].error = Some("stop_inhibited");
                }
                Err(_) => {
                    self.abort_scan_on_io_error(&mut snapshot, axis, dof, false);
                    break;
                }
            }
        }

        // Post-final-reply quiet window drain: catch any queued/delayed duplicate before declaring clean.
        const FINAL_QUIET_WINDOW: Duration = Duration::from_millis(1);
        if !snapshot.aborted_on_rx_error && !snapshot.aborted_on_tx_error && dof > 0 {
            if self.now() >= effective_deadline {
                if snapshot.joints[dof - 1].error.is_none() { snapshot.joints[dof - 1].error = Some("deadline_exceeded"); }
            } else {
                match self.scan_drain_quiet_window(&mut parser, FINAL_QUIET_WINDOW, effective_deadline) {
                    Ok(r) if r.saw_response || r.saw_stray => snapshot.late_or_ambiguous_reply = true,
                    Ok(r) if !r.quiet_complete => if snapshot.joints[dof - 1].error.is_none() {
                        snapshot.joints[dof - 1].error = Some(if parser.rx_packets >= parser.max_rx_packets { "rx_budget_exhausted" } else { "deadline_exceeded" });
                    },
                    Ok(_) => {}
                    Err(_) => snapshot.aborted_on_rx_error = true,
                }
            }
        }

        self.rt.input_len = 0;
        self.rt.pending_query = None;

        Ok(snapshot)
    }
}

fn validate_discovery_options(options: &FashionStarDiscoveryOptions) -> Result<(), ArmDriverError> {
    if options.candidate_ids.is_empty() {
        return Err(ArmDriverError::ProtocolStatic("FashionStar discovery candidate_ids must be non-empty"));
    }
    if options.total_timeout.is_zero() || options.per_id_timeout.is_zero() {
        return Err(ArmDriverError::ProtocolStatic("FashionStar discovery timeouts must be > 0"));
    }
    if options.max_rx_packets == 0 {
        return Err(ArmDriverError::ProtocolStatic("FashionStar discovery max_rx_packets must be > 0"));
    }
    let mut seen = [false; 256];
    for &id in &options.candidate_ids {
        if id > MAX_SERVO_ID {
            return Err(ArmDriverError::Protocol(format!("FashionStar discovery candidate ID 0x{id:02X} is outside valid unicast range 0x00..=0xFD")));
        }
        if seen[usize::from(id)] {
            return Err(ArmDriverError::Protocol(format!("FashionStar discovery duplicate candidate ID 0x{id:02X}")));
        }
        seen[usize::from(id)] = true;
    }
    Ok(())
}
