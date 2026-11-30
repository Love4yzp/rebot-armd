//! Milestone A1 focused wire regressions for the rate-independent Feetech Line.

use armd::protocol::feetech::testing_line::{
    ClosureOutcome, EchoMode, ExchangeKind, FenceSources, Line, PumpBudget, PumpOutcome,
    QuarantineReason, RxFrame, RxSinkBuf, Tx, TxClass, TxFence, TxRefusal, TxRequest, WriteClosure,
    ABSOLUTE_BYTE_CEILING, DEFAULT_BYTE_CEILING, QUARANTINE_ATTEMPT_GUARD,
    QUARANTINE_QUIET_WINDOW, SHAPE_REUSE_GUARD,
};
use super::*;

const IDS6: [u8; 6] = [1, 2, 3, 4, 5, 6];

#[derive(Clone, Copy)]
struct Chunk { at: Instant, buf: [u8; 64], len: usize }
struct WireFakeState {
    torque_on: [bool; 6], tx_calls: usize, tx_accepted: usize, chunks: [Option<Chunk>; 24],
    tx_outq: Option<usize>, write_delay: Duration, short_write: Option<usize>, trip_fence: bool,
}
#[derive(Clone)]
struct WireFake { clock: Arc<Clock>, state: Arc<Mutex<WireFakeState>>, abort: Arc<AtomicBool> }

impl WireFake {
    fn new(torque_on: [bool; 6]) -> Self {
        Self { clock: Arc::new(Clock::default()), abort: Arc::new(AtomicBool::new(false)), state: Arc::new(Mutex::new(WireFakeState { torque_on, tx_calls: 0, tx_accepted: 0, chunks: [None; 24], tx_outq: Some(0), write_delay: Duration::ZERO, short_write: None, trip_fence: false })) }
    }
    fn now(&self) -> Instant { self.clock.now() }
    fn advance(&self, d: Duration) { self.clock.inner.advance(d); }
    fn enqueue(&self, at: Instant, bytes: &[u8]) {
        let mut st = self.state.lock().unwrap();
        let mut buf = [0u8; 64];
        buf[..bytes.len()].copy_from_slice(bytes);
        let n = st.chunks.iter().take_while(|c| c.is_some()).count();
        let pos = st.chunks[..n].iter().position(|c| c.unwrap().at > at).unwrap_or(n);
        for i in (pos..n).rev() { st.chunks[i + 1] = st.chunks[i]; }
        st.chunks[pos] = Some(Chunk { at, buf, len: bytes.len() });
    }
    fn sources(&self) -> FenceSources<'_> { FenceSources { abort_flag: Some(&self.abort), ..FenceSources::default() } }
    fn release(&self, seq: u64, tx: u16, rx: u16, ms: u64) -> ReleaseIo {
        ReleaseIo { release_seq: seq, tx_cutoff: self.now() + Duration::from_millis(ms), rx_remaining: rx, tx_remaining: tx }
    }
}

impl Transport for WireFake {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone()) }
    fn supports_bounded_io(&self) -> bool { true }
    fn tx_wire_budget(&self, len: usize) -> Duration { Duration::from_micros(700 + (len as u64) * 10) }
    fn tx_outq_bytes(&self) -> Option<usize> { self.state.lock().unwrap().tx_outq }
    fn write_bounded_fenced(&mut self, buf: &[u8], deadline: Instant, check: &mut dyn FnMut() -> bool) -> Result<(), BoundedIoError> {
        let mut st = self.state.lock().unwrap();
        st.tx_calls += 1;
        if deadline.saturating_duration_since(self.now()) < self.tx_wire_budget(buf.len()) { return Err(BoundedIoError::BudgetExhausted); }
        if std::mem::take(&mut st.trip_fence) { self.abort.store(true, Ordering::SeqCst); }
        if !check() { return Err(BoundedIoError::Fenced); }
        let delay = std::mem::take(&mut st.write_delay);
        if !delay.is_zero() { self.clock.inner.advance(delay); }
        if let Some(written) = st.short_write.take() { return Err(BoundedIoError::ShortWrite { written }); }
        if buf.len() >= 8 && buf[2] == BROADCAST_ID && buf[4] == INST_SYNC_WRITE && buf[5] == REG_GOAL_POSITION && buf[6] == 2 {
            for e in buf[7..buf.len() - 1].chunks_exact(3) { if (1..=6).contains(&e[0]) { st.torque_on[usize::from(e[0] - 1)] = true; } }
        }
        st.tx_accepted += 1;
        Ok(())
    }
    fn try_read_nonblocking(&mut self, out: &mut [u8]) -> Result<usize, BoundedIoError> {
        let (now, mut st) = (self.now(), self.state.lock().unwrap());
        let Some(mut ch) = st.chunks[0] else { return Ok(0); };
        if ch.at > now { return Ok(0); }
        let n = ch.len.min(out.len());
        out[..n].copy_from_slice(&ch.buf[..n]);
        if n < ch.len { ch.buf.copy_within(n..ch.len, 0); ch.len -= n; st.chunks[0] = Some(ch); } else { st.chunks.copy_within(1.., 0); st.chunks[23] = None; }
        Ok(n)
    }
    fn read_bounded_fenced(&mut self, out: &mut [u8], deadline: Instant, check: &mut dyn FnMut() -> bool) -> Result<usize, BoundedIoError> {
        if !check() { return Err(BoundedIoError::Fenced); }
        let next = self.state.lock().unwrap().chunks[0].map(|c| c.at);
        let wake = next.map_or(deadline, |at| at.min(deadline));
        if wake > self.now() { self.clock.inner.advance(wake - self.now()); }
        if !check() { return Err(BoundedIoError::Fenced); }
        if self.now() >= deadline && next.is_none_or(|at| at >= deadline) { return Ok(0); }
        self.try_read_nonblocking(out)
    }
    fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Ok(0) }
    fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> { Ok(0) }
    fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
}

fn sframe(id: u8, err: u8, p: &[u8]) -> Vec<u8> {
    let len = (p.len() + 2) as u8;
    let mut f = vec![0xff, 0xff, id, len, err];
    f.extend_from_slice(p); f.push(calculate_checksum(id, len, err, p)); f
}
fn sr(ids: &[u8], reg: u8, len: u8) -> Vec<u8> { build_sync_read(ids, reg, len).unwrap() }
fn goal_pkt(ids: &[u8], steps: u16) -> Vec<u8> { build_sync_write_positions(&ids.iter().map(|&id| (id, steps)).collect::<Vec<_>>()).unwrap() }
fn toff_pkt(ids: &[u8], val: u8) -> Vec<u8> { build_sync_write(REG_TORQUE_ENABLE, 1, &ids.iter().map(|&id| (id, vec![val])).collect::<Vec<_>>()).unwrap() }
fn pump(l: &mut Line<WireFake>, max_probes: u16, deadline: Instant, wait: bool, sink: &mut RxSinkBuf) -> PumpOutcome {
    l.pump_bounded(PumpBudget { max_probes, deadline, allow_bounded_wait: wait }, sink, &mut || true).unwrap()
}
fn intake(l: &mut Line<WireFake>, f: &WireFake, seq: u64, ms: u64) {
    l.begin_release(f.release(seq, 3, 64, ms));
    assert!(pump(l, 4, f.now() + Duration::from_millis(ms), false, &mut RxSinkBuf::new(f.now())).saw_empty);
}
fn setup(torque_on: [bool; 6], mode: EchoMode, ms: u64) -> (WireFake, Line<WireFake>) {
    let f = WireFake::new(torque_on);
    let mut l = Line::new(f.clone());
    l.set_echo_mode(mode); l.set_strict_byte_gate(true); intake(&mut l, &f, 1, ms); (f, l)
}
fn req(f: &WireFake, class: TxClass, reply: bool, tx_ms: u64) -> TxRequest {
    TxRequest { class, expect_reply: reply, tx_deadline: f.now() + Duration::from_millis(tx_ms), close_deadline: Some(f.now() + Duration::from_millis(18)), positive_window: reply.then_some(Duration::from_micros(9500)), reply_window: reply.then_some(Duration::from_millis(15)), min_close_reserve: Duration::from_micros(500) }
}
fn tx_ok(l: &mut Line<WireFake>, f: &WireFake, c: TxClass, r: bool, pkt: &[u8]) -> usize {
    let out = l.tx_exchange(req(f, c, r, 4), pkt, &TxFence::NONE, &f.sources());
    assert!(matches!(out.tx, Tx::Proven { .. }), "expected Proven for {c:?}, got {:?}", out.tx);
    out.total_wire_bytes
}
fn tx_ref(l: &mut Line<WireFake>, f: &WireFake, c: TxClass, r: bool, pkt: &[u8], exp: TxRefusal) {
    assert_eq!(l.tx_exchange(req(f, c, r, 4), pkt, &TxFence::NONE, &f.sources()).tx, Tx::NotSent(exp), "class={c:?}");
}
fn enq_ids(f: &WireFake, at: Instant, ids: &[u8], p: &[u8]) { for &id in ids { f.enqueue(at, &sframe(id, 0, p)); } }
fn enq_seg_auth(f: &WireFake, t0: Instant, echo: &[u8], split_ids: &[u8]) {
    let mut t = t0 + Duration::from_micros(900);
    f.enqueue(t, echo);
    for id in IDS6 {
        t += Duration::from_micros(200);
        let fr = sframe(id, 0, &[1]);
        if split_ids.contains(&id) { f.enqueue(t, &fr[..3]); t += Duration::from_micros(200); f.enqueue(t, &fr[3..]); } else { f.enqueue(t, &fr); }
    }
}

#[test]
fn a1_pre_tx_byte_ceiling_and_banned_shapes_reject_with_zero_writes() {
    let (fake, mut line) = setup([false; 6], EchoMode::Required, 18);
    let cases: &[(TxClass, bool, Vec<u8>, TxRefusal)] = &[
        (TxClass::AuthorityRead, true, sr(&[1, 2, 3, 4, 5, 6, 7], REG_TORQUE_ENABLE, 1), TxRefusal::ByteCeilingExceeded { bytes: 64, ceiling: DEFAULT_BYTE_CEILING }),
        (TxClass::PoseRead, true, sr(&[1, 2, 3, 4, 5, 6, 7], REG_PRESENT_POSITION, 2), TxRefusal::ByteCeilingExceeded { bytes: 71, ceiling: ABSOLUTE_BYTE_CEILING }),
        (TxClass::AncillaryRead, true, sr(&IDS6, REG_PRESENT_POSITION, 8), TxRefusal::ByteCeilingExceeded { bytes: 98, ceiling: DEFAULT_BYTE_CEILING }),
        (TxClass::TorqueRead, true, sr(&[1, 2, 3], REG_TORQUE_ENABLE, 10), TxRefusal::ByteCeilingExceeded { bytes: 59, ceiling: DEFAULT_BYTE_CEILING }),
        (TxClass::TorqueRead, true, sr(&[1, 2, 3, 4], REG_TORQUE_ENABLE, 3), TxRefusal::InvalidShape("FEETECH_TRANSITION_GROUP_TOO_LARGE")),
        (TxClass::Read, true, sr(&[1], REG_TORQUE_ENABLE, 24), TxRefusal::InvalidShape("FEETECH_FUSED_LEN_24_REJECTED")),
        (TxClass::AuthorityRead, true, sr(&IDS6, REG_TORQUE_ENABLE, 2), TxRefusal::InvalidShape("FEETECH_RETIRED_SHAPE_0X28_2")),
        (TxClass::Read, true, sr(&IDS6, REG_TORQUE_ENABLE, 1), TxRefusal::InvalidShape("FEETECH_RESERVED_AUTHORITY_SHAPE")),
        (TxClass::Read, true, build_read_array(1, REG_TORQUE_ENABLE, 1).to_vec(), TxRefusal::InvalidShape("FEETECH_RESERVED_AUTHORITY_SHAPE")),
        (TxClass::Read, true, sr(&[1, 2, 3], REG_PRESENT_POSITION, 8), TxRefusal::InvalidShape("FEETECH_RESERVED_POSE_SHAPE")),
        (TxClass::TorqueOffProtective, true, build_set_torque_array(BROADCAST_ID, false).to_vec(), TxRefusal::InvalidShape("FEETECH_BROADCAST_WRITE_NO_REPLY")),
        (TxClass::TorqueOffProtective, false, build_set_torque_array(1, false).to_vec(), TxRefusal::InvalidShape("FEETECH_UNICAST_WRITE_REQUIRES_ACK")),
        (TxClass::TorqueOffProtective, false, toff_pkt(&[1], 1), TxRefusal::InvalidShape("FEETECH_INVALID_TX_PACKET")),
        (TxClass::TorqueOffProtective, false, toff_pkt(&(1..=25).collect::<Vec<_>>(), 0), TxRefusal::ByteCeilingExceeded { bytes: 58, ceiling: DEFAULT_BYTE_CEILING }),
        (TxClass::AuthorityRead, true, sr(&[1, 1], REG_TORQUE_ENABLE, 1), TxRefusal::InvalidShape("FEETECH_INVALID_EXCHANGE")),
    ];
    for (c, r, p, exp) in cases { tx_ref(&mut line, &fake, *c, *r, p, *exp); }
    let st = fake.state.lock().unwrap();
    assert_eq!((st.tx_calls, st.torque_on, sync_read_exchange_bytes(6, 1), sync_read_exchange_bytes(6, 2), sync_read_exchange_bytes(3, 8)), (0, [false; 6], 56, 62, 53));
}

#[test]
fn a1_goal_echo_and_queue_interlock_blocks_rx_tx_across_releases_until_exact_drain() {
    let (fake, mut line) = setup([true; 6], EchoMode::Required, 18);
    let (goal, pose, auth) = (goal_pkt(&IDS6, 2048), sr(&IDS6, REG_PRESENT_POSITION, 2), sr(&IDS6, REG_TORQUE_ENABLE, 1));
    assert_eq!((tx_ok(&mut line, &fake, TxClass::Hold, false, &goal), line.pending_echo_remaining()), (26, 26));
    tx_ref(&mut line, &fake, TxClass::PoseRead, true, &pose, TxRefusal::EchoPending);
    line.end_release(); fake.advance(Duration::from_millis(20)); line.begin_release(fake.release(2, 3, 64, 18));
    let mut sink = RxSinkBuf::new(fake.now());
    assert!(!pump(&mut line, 4, fake.now() + Duration::from_millis(2), false, &mut sink).saw_empty);
    tx_ref(&mut line, &fake, TxClass::PoseRead, true, &pose, TxRefusal::EchoPending);
    fake.enqueue(fake.now(), &goal[..12]);
    assert!(!pump(&mut line, 4, fake.now() + Duration::from_millis(3), false, &mut sink).saw_empty && line.pending_echo_remaining() == 14);
    tx_ref(&mut line, &fake, TxClass::PoseRead, true, &pose, TxRefusal::EchoPending);
    fake.state.lock().unwrap().tx_outq = Some(2);
    fake.enqueue(fake.now(), &goal[12..]);
    let p2 = pump(&mut line, 4, fake.now() + Duration::from_millis(4), false, &mut sink);
    assert!(p2.echo_complete && !p2.saw_empty && !line.has_pending_echo());
    tx_ref(&mut line, &fake, TxClass::PoseRead, true, &pose, TxRefusal::QueueNotEmpty);
    assert_eq!(fake.state.lock().unwrap().tx_calls, 1);
    fake.state.lock().unwrap().tx_outq = Some(0);
    assert!(pump(&mut line, 2, fake.now() + Duration::from_millis(5), false, &mut sink).saw_empty);
    assert_eq!(tx_ok(&mut line, &fake, TxClass::PoseRead, true, &pose), 62);
    tx_ref(&mut line, &fake, TxClass::AuthorityRead, true, &auth, TxRefusal::ExchangeOpen);
    let mut wire = pose.clone();
    for id in IDS6 { wire.extend_from_slice(&sframe(id, 0, &(2048u16 + u16::from(id)).to_le_bytes())); }
    assert_eq!(wire.len(), 62);
    fake.enqueue(fake.now() + Duration::from_millis(1), &wire);
    let mut psink = RxSinkBuf::new(fake.now());
    let pr = pump(&mut line, 17, fake.now() + Duration::from_millis(12), true, &mut psink);
    assert!(pr.saw_empty && pr.exchange_complete && psink.as_slice().len() == 6);
    assert_eq!((line.close_exchange(Some(fake.now() + Duration::from_millis(2))).outcome, fake.state.lock().unwrap().tx_calls), (ClosureOutcome::CleanComplete, 2));
}

#[test]
fn a1_read_probe_metering_max_segmentation_17_one_over_cap_and_3tx_batch() {
    let (fake, mut line) = setup([true; 6], EchoMode::Required, 18);
    let (auth, pose, goal) = (sr(&IDS6, REG_TORQUE_ENABLE, 1), sr(&IDS6, REG_PRESENT_POSITION, 2), goal_pkt(&IDS6, 2048));
    let t0 = fake.now();
    assert_eq!(tx_ok(&mut line, &fake, TxClass::AuthorityRead, true, &auth), 56);
    enq_seg_auth(&fake, t0, &auth, &[3]);
    let mut sink = RxSinkBuf::new(t0);
    let pa = no_alloc(|| pump(&mut line, 17, t0 + Duration::from_millis(12), true, &mut sink));
    assert_eq!((pa.probes_used, pa.budget_exhausted, pa.saw_empty, line.close_exchange(Some(t0 + Duration::from_millis(18))).outcome), (17, false, true, ClosureOutcome::CleanComplete));
    assert_eq!(tx_ok(&mut line, &fake, TxClass::PoseRead, true, &pose), 62);
    let mut pwire = pose.clone();
    for id in IDS6 { pwire.extend_from_slice(&sframe(id, 0, &2048u16.to_le_bytes())); }
    fake.enqueue(fake.now() + Duration::from_millis(1), &pwire);
    assert!(pump(&mut line, 17, t0 + Duration::from_millis(14), true, &mut RxSinkBuf::new(fake.now())).saw_empty);
    assert_eq!(line.close_exchange(Some(t0 + Duration::from_millis(18))).outcome, ClosureOutcome::CleanComplete);
    assert_eq!(tx_ok(&mut line, &fake, TxClass::Motion, false, &goal), 26);
    fake.enqueue(fake.now() + Duration::from_millis(1), &goal);
    assert_eq!(pump(&mut line, 3, t0 + Duration::from_millis(18), true, &mut RxSinkBuf::new(fake.now())).probes_used, 3);
    assert!(matches!(line.close_write(Some(t0 + Duration::from_millis(18))), WriteClosure::Clean { .. }));
    tx_ref(&mut line, &fake, TxClass::Read, true, &build_ping_array(1), TxRefusal::NoBudget);
    let used = line.end_release();
    assert!(used.tx == 3 && used.rx <= 41);

    let (fake2, mut line2) = setup([false; 6], EchoMode::Required, 18);
    let t1 = fake2.now();
    tx_ok(&mut line2, &fake2, TxClass::AuthorityRead, true, &auth);
    enq_seg_auth(&fake2, t1, &auth, &[3, 6]);
    let over = pump(&mut line2, 17, t1 + Duration::from_millis(15), true, &mut RxSinkBuf::new(t1));
    assert_eq!((over.probes_used, over.budget_exhausted, over.saw_empty), (17, true, false));
    assert!(matches!(line2.close_exchange(Some(t1 + Duration::from_millis(18))).outcome, ClosureOutcome::Quarantined(QuarantineReason::ParserNotAtBoundary | QuarantineReason::UnprovenDrain)));
    tx_ref(&mut line2, &fake2, TxClass::Hold, false, &goal, TxRefusal::Quarantine);
    assert_eq!(fake2.state.lock().unwrap().torque_on, [false; 6]);
}

#[test]
fn a1_timely_late_subset_missing_positions_and_negative_preservation() {
    let auth = sr(&IDS6, REG_TORQUE_ENABLE, 1);
    for missing in 0..6usize {
        let (fake, mut line) = setup([false; 6], EchoMode::Required, 20);
        let (q, late_idx) = (fake.now(), (missing + 1) % 6);
        tx_ok(&mut line, &fake, TxClass::AuthorityRead, true, &auth);
        fake.enqueue(q + Duration::from_millis(1), &auth);
        for (i, &id) in IDS6.iter().enumerate().filter(|(i, _)| *i != missing) {
            let (at, err) = if i == late_idx { (q + Duration::from_millis(11), 0x04) } else { (q + Duration::from_millis(2), 0) };
            fake.enqueue(at, &sframe(id, err, &[1]));
        }
        let mut sink = RxSinkBuf::new(q);
        assert!(pump(&mut line, 17, q + Duration::from_millis(15), true, &mut sink).saw_empty);
        let cl = line.close_exchange(Some(q + Duration::from_millis(18)));
        assert_eq!((cl.outcome, cl.missing_mask, cl.late_mask, line.is_quarantined()), (ClosureOutcome::CleanSubset, 1u8 << missing, 1u8 << late_idx, false));
        let lf = sink.as_slice().iter().find(|f| f.id == IDS6[late_idx]).unwrap();
        assert!(lf.attributed && lf.late && lf.error == 0x04 && lf.req_started_at == Some(q));
    }
    let (fake, mut line) = setup([false; 6], EchoMode::Absent, 20);
    let q = fake.now();
    tx_ok(&mut line, &fake, TxClass::AuthorityRead, true, &auth);
    for (i, &id) in IDS6.iter().enumerate() { fake.enqueue(q + Duration::from_millis(if i == 5 { 10 } else { 2 }), &sframe(id, 0, &[1])); }
    assert!(pump(&mut line, 17, q + Duration::from_millis(15), true, &mut RxSinkBuf::new(q)).saw_empty);
    let cl = line.close_exchange(Some(q + Duration::from_millis(18)));
    assert_eq!((cl.outcome, cl.timely_mask, cl.late_mask, line.is_quarantined()), (ClosureOutcome::CleanCompleteLate, 0x1f, 0x20, false));
    fake.advance(Duration::from_millis(20)); intake(&mut line, &fake, 2, 20);
    let q2 = fake.now();
    tx_ok(&mut line, &fake, TxClass::AuthorityRead, true, &auth);
    assert!(pump(&mut line, 17, q2 + Duration::from_millis(15), true, &mut RxSinkBuf::new(q2)).saw_empty);
    assert_eq!(line.close_exchange(Some(q2 + Duration::from_millis(18))).outcome, ClosureOutcome::CleanAllMissing);
    fake.advance(Duration::from_millis(20)); intake(&mut line, &fake, 3, 20);
    let q3 = fake.now();
    tx_ok(&mut line, &fake, TxClass::AuthorityRead, true, &auth);
    fake.enqueue(q3 + Duration::from_millis(2), &sframe(1, 0x08, &[0]));
    let mut sink3 = RxSinkBuf::new(q3);
    let _ = pump(&mut line, 17, q3 + Duration::from_millis(12), true, &mut sink3);
    assert_eq!(line.close_exchange(Some(q3 + Duration::from_millis(18))).outcome, ClosureOutcome::Quarantined(QuarantineReason::TruncatedWindow));
    assert!(line.is_quarantined() && sink3.as_slice()[0].attributed && sink3.as_slice()[0].params[0] == 0 && sink3.as_slice()[0].error == 0x08);
}

#[test]
fn a1_15ms_reuse_50ms_quarantine_anomalies_late_quiet_and_reopen() {
    let (fake, mut line) = setup([false; 6], EchoMode::Absent, 18);
    let (auth, pose, anc_a, anc_b) = (sr(&IDS6, REG_TORQUE_ENABLE, 1), sr(&IDS6, REG_PRESENT_POSITION, 2), sr(&[1, 2, 3], REG_PRESENT_POSITION, 8), sr(&[4, 5, 6], REG_PRESENT_POSITION, 8));
    let q0 = fake.now();
    tx_ok(&mut line, &fake, TxClass::AuthorityRead, true, &auth);
    enq_ids(&fake, q0 + Duration::from_millis(1), &IDS6, &[1]);
    assert!(pump(&mut line, 17, q0 + Duration::from_millis(10), true, &mut RxSinkBuf::new(q0)).saw_empty);
    assert_eq!(line.close_exchange(Some(q0 + Duration::from_millis(18))).outcome, ClosureOutcome::CleanComplete);
    tx_ref(&mut line, &fake, TxClass::AuthorityRead, true, &auth, TxRefusal::ShapeReuseGuard);
    tx_ref(&mut line, &fake, TxClass::Read, true, &build_read_array(1, REG_LOCK, 1), TxRefusal::ShapeReuseGuard);
    assert_eq!(line.spacing_skips(), 2);
    tx_ok(&mut line, &fake, TxClass::PoseRead, true, &pose);
    enq_ids(&fake, fake.now() + Duration::from_millis(1), &IDS6, &2048u16.to_le_bytes());
    assert!(pump(&mut line, 17, fake.now() + Duration::from_millis(5), true, &mut RxSinkBuf::new(fake.now())).saw_empty);
    assert_eq!(line.close_exchange(Some(q0 + Duration::from_millis(18))).outcome, ClosureOutcome::CleanComplete);
    fake.advance((q0 + SHAPE_REUSE_GUARD).saturating_duration_since(fake.now())); line.end_release(); intake(&mut line, &fake, 2, 18);
    let qa = fake.now();
    tx_ok(&mut line, &fake, TxClass::AncillaryRead, true, &anc_a);
    enq_ids(&fake, qa + Duration::from_millis(1), &[1, 2, 3], &[0; 8]);
    assert!(pump(&mut line, 17, qa + Duration::from_millis(5), true, &mut RxSinkBuf::new(qa)).saw_empty);
    assert_eq!(line.close_exchange(Some(qa + Duration::from_millis(18))).outcome, ClosureOutcome::CleanComplete);
    tx_ref(&mut line, &fake, TxClass::AncillaryRead, true, &anc_b, TxRefusal::ShapeReuseGuard);

    let mut bad_csum = sframe(2, 0, &[1]);
    *bad_csum.last_mut().unwrap() ^= 0xff;
    for bad in [sframe(9, 0, &[1]), sframe(1, 0, &[1]), sframe(2, 0, &[1, 2]), bad_csum, sframe(2, 0, &[1])[..4].to_vec()] {
        let (f, mut l) = setup([false; 6], EchoMode::Absent, 18);
        let qb = f.now();
        tx_ok(&mut l, &f, TxClass::AuthorityRead, true, &auth);
        f.enqueue(qb + Duration::from_millis(1), &sframe(1, 0x04, &[0]));
        f.enqueue(qb + Duration::from_millis(2), &bad);
        let mut bs = RxSinkBuf::new(qb);
        let _ = pump(&mut l, 17, qb + Duration::from_millis(5), true, &mut bs);
        assert!(matches!(l.close_exchange(Some(qb + Duration::from_millis(18))).outcome, ClosureOutcome::Quarantined(_)));
        assert!(l.is_quarantined() && bs.as_slice()[0].attributed && bs.as_slice()[0].error == 0x04);
    }

    let (fq, mut lq) = setup([false; 6], EchoMode::Required, 18);
    let qb = fq.now();
    tx_ok(&mut lq, &fq, TxClass::AuthorityRead, true, &auth);
    let mut bad_echo = auth.clone(); bad_echo[0] = 0x00;
    fq.enqueue(qb + Duration::from_millis(1), &bad_echo);
    let mut ds = RxSinkBuf::new(qb);
    assert!(pump(&mut lq, 8, qb + Duration::from_millis(3), true, &mut ds).saw_surplus);
    assert_eq!(lq.quarantine_reason(), Some(QuarantineReason::EchoMismatch));
    lq.end_release();
    let drain_at = |l: &mut Line<WireFake>, target: Instant, seq: u64, d: &mut RxSinkBuf| {
        fq.advance(target.saturating_duration_since(fq.now()));
        l.begin_release(fq.release(seq, 3, 64, 18));
        let o = pump(l, 4, fq.now() + Duration::from_millis(2), false, d); l.end_release(); o
    };
    fq.enqueue(qb + Duration::from_millis(40), &[0xaa]);
    assert!(drain_at(&mut lq, qb + Duration::from_millis(40), 2, &mut ds).saw_surplus);
    for (seq, ms) in [(3, 50u64), (4, 59)] { drain_at(&mut lq, qb + Duration::from_millis(ms), seq, &mut ds); assert!(lq.is_quarantined()); }
    drain_at(&mut lq, qb + QUARANTINE_ATTEMPT_GUARD + Duration::from_millis(10), 5, &mut ds);
    assert!(!lq.is_quarantined() && fq.now() >= qb + Duration::from_millis(40) + QUARANTINE_QUIET_WINDOW);
    let reopen_at = fq.now();
    lq.mark_reopened();
    assert_eq!(lq.quarantine_reason(), Some(QuarantineReason::Reopened));
    drain_at(&mut lq, reopen_at + Duration::from_millis(49), 6, &mut ds); assert!(lq.is_quarantined());
    drain_at(&mut lq, reopen_at + QUARANTINE_ATTEMPT_GUARD, 7, &mut ds); assert!(!lq.is_quarantined());
}

#[test]
fn a1_delayed_write_pre_post_clocks_overrun_short_write_and_fence() {
    let (fake, mut line) = setup([false; 6], EchoMode::Required, 18);
    let (srcs, goal, auth) = (fake.sources(), goal_pkt(&IDS6, 2048), sr(&IDS6, REG_TORQUE_ENABLE, 1));
    fake.state.lock().unwrap().trip_fence = true;
    assert_eq!(line.tx_exchange(req(&fake, TxClass::Motion, false, 4), &goal, &TxFence::motion_or_enable(None, None, None), &srcs).tx, Tx::NotSent(TxRefusal::Fence));
    { let st = fake.state.lock().unwrap(); assert!(!line.is_quarantined() && st.tx_accepted == 0 && st.torque_on == [false; 6]); }
    fake.abort.store(false, Ordering::SeqCst);
    let pre = fake.now();
    fake.state.lock().unwrap().write_delay = Duration::from_millis(3);
    let tx_r = line.tx_exchange(req(&fake, TxClass::AuthorityRead, true, 5), &auth, &TxFence::NONE, &srcs);
    let Tx::Proven { at: post } = tx_r.tx else { panic!("expected Proven") };
    assert_eq!((tx_r.started_at, post - tx_r.started_at), (pre, Duration::from_millis(3)));
    let mut wire = auth.clone();
    for id in IDS6 { wire.extend_from_slice(&sframe(id, 0, &[0])); }
    fake.enqueue(post + Duration::from_millis(1), &wire);
    let mut sink = RxSinkBuf::new(post);
    assert!(pump(&mut line, 17, pre + Duration::from_millis(15), true, &mut sink).saw_empty);
    assert_eq!((sink.as_slice()[0].req_started_at, line.close_exchange(Some(pre + Duration::from_millis(18))).outcome), (Some(pre), ClosureOutcome::CleanComplete));

    let (fake_on, mut line_on) = setup([true; 6], EchoMode::Required, 18);
    let srcs_on = fake_on.sources();
    let hold_req = |t: Instant, tx_us: u64, close_ms: u64, res_us: u64| TxRequest { class: TxClass::Hold, expect_reply: false, tx_deadline: t + Duration::from_micros(tx_us), close_deadline: Some(t + Duration::from_millis(close_ms)), positive_window: None, reply_window: None, min_close_reserve: Duration::from_micros(res_us) };
    let t0 = fake_on.now();
    fake_on.state.lock().unwrap().write_delay = Duration::from_millis(3);
    let late_ok = line_on.tx_exchange(hold_req(t0, 2500, 8, 500), &goal, &TxFence::NONE, &srcs_on);
    assert!(matches!(late_ok.tx, Tx::Proven { .. }) && late_ok.overran_deadline && !late_ok.overran_closure && !line_on.is_quarantined());
    fake_on.enqueue(fake_on.now() + Duration::from_millis(1), &goal);
    assert!(pump(&mut line_on, 3, t0 + Duration::from_millis(8), true, &mut RxSinkBuf::new(fake_on.now())).saw_empty);
    assert!(matches!(line_on.close_write(Some(t0 + Duration::from_millis(8))), WriteClosure::Clean { .. }));
    let t1 = fake_on.now();
    fake_on.state.lock().unwrap().write_delay = Duration::from_millis(6);
    let past = line_on.tx_exchange(hold_req(t1, 2500, 4, 500), &goal, &TxFence::NONE, &srcs_on);
    assert!(matches!(past.tx, Tx::Proven { .. }) && past.overran_closure && line_on.quarantine_reason() == Some(QuarantineReason::ClosureDeadlineExceeded));
    fake_on.enqueue(fake_on.now() + Duration::from_micros(500), &goal);
    let _ = pump(&mut line_on, 4, fake_on.now() + Duration::from_millis(3), true, &mut RxSinkBuf::new(fake_on.now()));
    assert_eq!(line_on.close_write(Some(t1 + Duration::from_millis(4))), WriteClosure::Quarantined(QuarantineReason::ClosureDeadlineExceeded));
    fake_on.advance(Duration::from_millis(60)); line_on.end_release(); intake(&mut line_on, &fake_on, 2, 18);
    assert_eq!(line_on.tx_exchange(hold_req(fake_on.now(), 4000, 2, 2000), &goal, &TxFence::NONE, &srcs_on).tx, Tx::NotSent(TxRefusal::WouldNotFit));
    fake_on.state.lock().unwrap().short_write = Some(10);
    assert!(matches!(line_on.tx_exchange(req(&fake_on, TxClass::Hold, false, 4), &goal, &TxFence::NONE, &srcs_on).tx, Tx::Unproven { .. }));
    assert_eq!(line_on.quarantine_reason(), Some(QuarantineReason::ShortWrite));
}

#[test]
fn a1_adapter_exact_class_dispatch_isolates_pose2_authority_and_lock_sinks() {
    let bus = Bus::new(true);
    let mut drv = driver_with_ids(&bus, true, vec![ID, ID + 1]);
    let t0 = bus.clock.now();
    let mut seq_before = [TorqueEvidence::UNKNOWN; 2];
    drv.rt_ext().unwrap().torque_evidence_into(&mut seq_before);
    let mk = |class, kind, reg, p: &[u8], err, late| {
        let mut f = RxFrame::empty(t0 + Duration::from_millis(2));
        f.id = ID; f.error = err; f.params_len = p.len() as u8; f.params[..p.len()].copy_from_slice(p);
        f.tx_class = Some(class); f.exchange_kind = Some(kind); f.request_register = Some(reg);
        f.request_params_len = p.len() as u8; f.target_index = Some(0); f.req_started_at = Some(t0); f.attributed = true; f.late = late; f
    };
    drv.testing_apply_attributed_frame(&mk(TxClass::PoseRead, ExchangeKind::PoseRead, REG_PRESENT_POSITION, &2100u16.to_le_bytes(), 0x04, true));
    assert!(drv.fresh_measured_position_for(0, Duration::from_millis(50)).is_none() && drv.motor_status[0] == 0x04);
    drv.testing_apply_attributed_frame(&mk(TxClass::PoseRead, ExchangeKind::PoseRead, REG_PRESENT_POSITION, &2100u16.to_le_bytes(), 0x20, false));
    assert!(drv.fresh_measured_position_for(0, Duration::from_millis(50)).is_some() && drv.motor_status[0] == 0x20 && drv.enable_state() == armd::model::EnableState::Unknown);
    drv.testing_apply_attributed_frame(&mk(TxClass::AuthorityRead, ExchangeKind::AuthorityRead, REG_TORQUE_ENABLE, &[1], 0, false));
    drv.testing_apply_attributed_frame(&mk(TxClass::Read, ExchangeKind::OtherRead, REG_TORQUE_ENABLE, &[1, 0, 0], 0, false));
    let mut seq_after = [TorqueEvidence::UNKNOWN; 2];
    drv.rt_ext().unwrap().torque_evidence_into(&mut seq_after);
    assert_eq!((seq_after[0].reads, seq_after[0].state), (seq_before[0].reads, seq_before[0].state));
}
