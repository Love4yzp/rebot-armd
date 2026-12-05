// TQ-PR4a Revision 2 tests: attempt-scoped dispatch attribution (`Unknown` on unproven/stale/legacy,
// single-source mutual exclusion, FashionStar short-write ambiguity, early rejection before reset).
// Included from `tests/safety/torque_shadow.rs`.

/// R2 Test 1: Early enable rejections on real Damiao, Feetech, FashionStar, and RobStride drivers
/// must NEVER report stale `Sent` bits from a prior attempt; stale/unproven attempts must mark the
/// shadow interval unverifiable instead of crediting comparisons.
#[test]
fn pr4a_r2_early_rejection_before_reset_never_reports_stale_sent_and_marks_unverifiable() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{ArmDriverError, DisableKind, FashionStarArmDriver, TorqueOutcome, TorqueProgress};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::protocol::robstride as rs_wire;
    use armd::torque::shadow_tap::ReleaseTapBuffer;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

    let count_sent_and_unknown = |recs: &[ShadowInputKind], dof: usize| -> (Vec<u32>, Vec<u32>) {
        let mut sent = vec![0u32; dof];
        let mut other_non_sent = vec![0u32; dof];
        for r in recs {
            if let ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                kind: WriteKind::Enable,
                target_mask,
                outcomes,
                ..
            }) = r
            {
                for ch in 0..dof {
                    if target_mask.contains(ch as u8) {
                        match outcomes[ch] {
                            MotorWriteOutcome::Sent => sent[ch] += 1,
                            MotorWriteOutcome::Unknown => other_non_sent[ch] += 1,
                            _ => {}
                        }
                    }
                }
            }
        }
        (sent, other_non_sent)
    };

    // 1a. Real Damiao: Attempt 1 succeeds (`Sent`), then pending disable makes Attempt 2 reject
    //     early at `if self.torque_hs.is_some()` BEFORE reset -> must NOT leak stale `Sent`!
    {
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let mut cfg = build_dm_config(true);
        cfg.damiao_gripper = None;
        let mut drv = build_dm_driver(bus.clone(), &cfg);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, Some(clock.clone()));
        let t1 = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: t1 + Duration::from_millis(12),
            rx_remaining: 32,
            tx_remaining: 16,
        });
        let r1 = drv.begin_torque_budgeted(true, 16);
        assert!(matches!(r1, Ok(TorqueProgress::Pending { .. }) | Ok(TorqueProgress::Done(_))));
        rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &r1, 7, t1);
        let r1p = if matches!(r1, Ok(TorqueProgress::Pending { .. })) {
            clock.advance(Duration::from_millis(5));
            bus.with(|s| s.push_all_feedback());
            let p = drv.poll_torque_budgeted(clock.now() + Duration::from_millis(10), 32);
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &p, 7, clock.now());
            p
        } else {
            r1
        };
        assert!(matches!(r1p, Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))));
        let _ = drv.end_release();
        rt.flush_and_drain_sync();

        // Start a disable transition so `torque_hs.is_some()` is true, then call `begin_torque(true)`
        // (hits early rejection at `enable.rs:94` BEFORE any reset).
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        bus.with(|s| s.silent_disable = true);
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t2 + Duration::from_millis(12),
            rx_remaining: 32,
            tx_remaining: 16,
        });
        let _ = drv.begin_disable_torque_budgeted(
            DisableKind::DisableProtective {
                reason: armd::driver::DisableProtectiveReason::ProcessExit,
            },
            16,
        );
        let r2 = drv.begin_torque_budgeted(true, 16);
        assert!(r2.is_err(), "Damiao must reject enable while disable transition is pending: {r2:?}");
        rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &r2, 7, t2);
        let pending = rt.test_commit_and_peek_pending();
        let kinds: Vec<ShadowInputKind> = pending.iter().map(|p| p.4).collect();
        let (sent, non_sent) = count_sent_and_unknown(&kinds, 7);
        assert_eq!(
            sent,
            vec![0; 7],
            "Damiao early rejection while transition pending must NOT emit stale Sent: sent={sent:?}"
        );
        assert_eq!(
            non_sent,
            vec![1; 7],
            "Damiao stale-attempt rejection must emit Unknown for all axes: non_sent={non_sent:?}"
        );
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
        assert!(
            hub.snapshot().ring.interval_unverifiable,
            "stale-attempt Unknown must mark interval unverifiable"
        );
    }

    // 1b. Real Feetech RT: Attempt 1 dispatches Preseed (`shadow_enable_proven = true`), then
    //     Attempt 2 rejects early on `FEETECH_ENABLE_POSE_UNVERIFIED` -> must NOT leak stale `Sent`!
    {
        struct FtEarly {
            clock: Arc<MockClock>,
            rx: VecDeque<u8>,
        }
        impl FtEarly {
            fn handle_tx(&mut self, data: &[u8]) {
                if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                    let push = |rx: &mut VecDeque<u8>, id: u8, reg: u8, count: usize| {
                        let mut params = vec![0u8; count];
                        if reg == ft_wire::REG_TORQUE_ENABLE && count >= 1 {
                            params[0] = 1;
                        } else if reg == ft_wire::REG_PRESENT_POSITION && count >= 2 {
                            params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                            if count >= 8 {
                                params[6] = 74;
                                params[7] = 30;
                            }
                        }
                        let len = (params.len() + 2) as u8;
                        let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                        pkt.extend_from_slice(&params);
                        let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                        pkt.push(!sum);
                        rx.extend(pkt);
                    };
                    if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                        for &sid in &data[7..data.len() - 1] {
                            push(&mut self.rx, sid, data[5], data[6] as usize);
                        }
                    }
                }
            }
        }
        impl Transport for FtEarly {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { self.handle_tx(d); Ok(d.len()) }
            fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> { self.handle_tx(d); Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_bounded_io(&self) -> bool { true }
            fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> { self.handle_tx(d); Ok(()) }
            fn write_bounded_fenced(&mut self, d: &[u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<(), armd::transport::BoundedIoError> {
                if !check() { return Err(armd::transport::BoundedIoError::Fenced); }
                self.write_bounded(d, dl)
            }
            fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, armd::transport::BoundedIoError> { self.try_read_nonblocking(b) }
            fn read_bounded_fenced(&mut self, b: &mut [u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<usize, armd::transport::BoundedIoError> {
                if !check() { return Err(armd::transport::BoundedIoError::Fenced); }
                self.read_bounded(b, dl)
            }
            fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, armd::transport::BoundedIoError> {
                let n = b.len().min(self.rx.len());
                for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
                Ok(n)
            }
            fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> { self.rx.clear(); Ok(()) }
            fn tx_outq_bytes(&self) -> Option<usize> { Some(0) }
        }

        let clock = Arc::new(MockClock::new());
        let mut drv = FeetechArmDriver::new(FtEarly { clock: clock.clone(), rx: VecDeque::new() }, vec![1, 2])
            .with_tx_echo(Some(false))
            .with_calibrated(true);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        let mut states = vec![JointState::default(); 2];
        // Populate valid feedback.
        for seq in 1..=2u64 {
            clock.advance(Duration::from_millis(20));
            let t = clock.now();
            drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: t + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
            let _ = drv.read_joint_states_budgeted(&mut states, t + Duration::from_millis(12), 64);
            let _ = drv.service_post_output();
            let _ = drv.end_release();
        }
        // Attempt 1: Preseed proves wire TX (`shadow_enable_proven = true`), then finishes.
        let mut tap = ReleaseTapBuffer::new();
        clock.advance(Duration::from_millis(20));
        let t1 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 3, tx_cutoff: t1 + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
        let r1 = drv.begin_torque_budgeted(true, 64);
        let _ = drv.service_post_output();
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();
        for step in 4..=10u64 {
            clock.advance(Duration::from_millis(45));
            let t = clock.now();
            drv.begin_release(ReleaseIo { release_seq: step, tx_cutoff: t + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
            let _ = drv.read_joint_states_budgeted(&mut states, t + Duration::from_millis(12), 64);
            let _ = drv.service_post_output();
            let p = drv.poll_torque_budgeted(t + Duration::from_millis(12), 64);
            tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &p, 2, t);
            let _ = drv.end_release();
            if matches!(p, Ok(TorqueProgress::Done(_))) {
                break;
            }
        }
        let _ = tap.sort_and_drain(|_, _| {});

        // Let feedback expire (> 250ms) so Attempt 2 rejects early on `FEETECH_ENABLE_POSE_UNVERIFIED`!
        clock.advance(Duration::from_millis(400));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 20, tx_cutoff: t2 + Duration::from_millis(12), rx_remaining: 64, tx_remaining: 8 });
        let r2 = drv.begin_torque_budgeted(true, 64);
        assert!(r2.is_err(), "Feetech must reject stale-feedback enable: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();
        let mut recs2 = Vec::new();
        let _ = tap.sort_and_drain(|_, k| recs2.push(k));
        let (sent2, _) = count_sent_and_unknown(&recs2, 2);
        assert_eq!(
            sent2,
            vec![0, 0],
            "Feetech early rejection must NOT leak previous attempt's Sent bits: sent2={sent2:?} recs2={recs2:?}"
        );
    }

    // 1c. Real FashionStar RT & RobStride RT: Attempt 1 succeeds (`dispatched_mask = 0x3`),
    //     Attempt 2 rejects early on `EstopInhibited` -> must NOT leak stale `Sent`!
    {
        struct FsOk { clock: Arc<MockClock> }
        impl FsOk {
            fn r(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Ok(0) }
            fn w(&mut self, p: &[u8]) -> Result<usize, TransportError> { Ok(p.len()) }
            fn rec(&mut self) -> Result<bool, TransportError> { Ok(true) }
        }
        impl Transport for FsOk {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        }
        let clock = Arc::new(MockClock::new());
        let abort = Arc::new(AtomicBool::new(false));
        let mut drv = FashionStarArmDriver::new(FsOk { clock: clock.clone() }, vec![1, 2])
            .with_bounded_serial_io(FsOk::r, FsOk::w, FsOk::rec);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
        drv.set_abort_flag(abort.clone());
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let mut tap = ReleaseTapBuffer::new();
        let t1 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 1, tx_cutoff: t1 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r1 = drv.begin_torque_budgeted(true, 16);
        assert!(r1.is_ok());
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();
        let _ = tap.sort_and_drain(|_, _| {});

        abort.store(true, Ordering::Release);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 2, tx_cutoff: t2 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r2 = drv.begin_torque_budgeted(true, 16);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "FS must reject on abort: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();
        let mut recs2 = Vec::new();
        let _ = tap.sort_and_drain(|_, k| recs2.push(k));
        let (sent2, _) = count_sent_and_unknown(&recs2, 2);
        assert_eq!(sent2, vec![0, 0], "FashionStar early rejection must NOT leak stale Sent: {recs2:?}");
    }

    {
        struct RsOk { clock: Arc<MockClock>, rx: VecDeque<(CanFrame, Instant)> }
        impl CanTransport for RsOk {
            fn transmit(&mut self, f: &CanFrame) -> Result<(), TransportError> {
                if f.is_extended && ((f.id >> 24) & 0x1F) == 3 {
                    let fb = CanFrame::new_extended(
                        rs_wire::build_feedback_extended_id(2, (f.id & 0xFF) as u8, 0xFD),
                        &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
                    ).unwrap();
                    self.rx.push_back((fb, self.clock.now()));
                }
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> { self.receive_with_rx_time().map(|(f, _)| f) }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                self.rx.pop_front().map(|(f, t)| (f, Some(CanRxTime::Monotonic(t)))).ok_or(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_nonblocking_rt(&self) -> bool { true }
            fn supports_bounded_flush(&self) -> bool { true }
            fn flush_is_noop(&self) -> bool { true }
        }
        let clock = Arc::new(MockClock::new());
        let abort = Arc::new(AtomicBool::new(false));
        let mut drv = RobStrideArmDriver::new(RsOk { clock: clock.clone(), rx: VecDeque::new() }, vec![1, 2]);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
        drv.set_abort_flag(abort.clone());
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let mut tap = ReleaseTapBuffer::new();
        let t1 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 1, tx_cutoff: t1 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r1 = drv.begin_torque_budgeted(true, 16);
        assert!(r1.is_ok());
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r1, 2, t1);
        let _ = drv.end_release();
        let _ = tap.sort_and_drain(|_, _| {});

        abort.store(true, Ordering::Release);
        clock.advance(Duration::from_millis(20));
        let t2 = clock.now();
        drv.begin_release(ReleaseIo { release_seq: 2, tx_cutoff: t2 + Duration::from_millis(12), rx_remaining: 16, tx_remaining: 16 });
        let r2 = drv.begin_torque_budgeted(true, 16);
        assert!(matches!(r2, Err(ArmDriverError::EstopInhibited)), "RS must reject on abort: {r2:?}");
        tap.tap_torque_progress_post_call(&drv, WriteKind::Enable, 0, &r2, 2, t2);
        let _ = drv.end_release();
        let mut recs2 = Vec::new();
        let _ = tap.sort_and_drain(|_, k| recs2.push(k));
        let (sent2, _) = count_sent_and_unknown(&recs2, 2);
        assert_eq!(sent2, vec![0, 0], "RobStride early rejection must NOT leak stale Sent: {recs2:?}");
    }
}

/// R2 Test 2: FashionStar RT short write turns into a deferral (`Pending`), so the shadow contract
/// MUST record `Unknown` for the affected axis (never `Sent`, never silent) and mark the interval
/// unverifiable.
#[test]
fn pr4a_r2_fashionstar_short_write_records_unknown_and_marks_unverifiable() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{FashionStarArmDriver, TorqueProgress};
    use std::sync::atomic::AtomicU64;

    struct FsShort { clock: Arc<MockClock> }
    impl FsShort {
        fn r(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Ok(0) }
        fn w(&mut self, p: &[u8]) -> Result<usize, TransportError> {
            // Short write: fewer bytes than `p.len()` -> `rt_write_packet` sets `partial_write=true`
            // and returns WouldBlock so `rt_service_enable` returns `Ok(Pending)`.
            Ok(p.len().saturating_sub(2).max(1))
        }
        fn rec(&mut self) -> Result<bool, TransportError> { Ok(true) }
    }
    impl Transport for FsShort {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    let clock = Arc::new(MockClock::new());
    let mut drv = FashionStarArmDriver::new(FsShort { clock: clock.clone() }, vec![1, 2])
        .with_bounded_serial_io(FsShort::r, FsShort::w, FsShort::rec);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let cfg = build_dm_config(true);
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::FashionStar, true, Some(clock.clone()));
    let t = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: t + Duration::from_millis(12),
        rx_remaining: 16,
        tx_remaining: 16,
    });
    let res = drv.begin_torque_budgeted(true, 16);
    assert!(matches!(res, Ok(TorqueProgress::Pending { .. })), "FS short write defers as Pending: {res:?}");
    rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &res, 2, t);
    let pending = rt.test_commit_and_peek_pending();
    let has_axis0_write = pending.iter().any(|(_, _, _, _, k)| {
        matches!(
            k,
            ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                kind: WriteKind::Enable,
                target_mask,
                outcomes,
                ..
            }) if target_mask.contains(0) && outcomes[0] == MotorWriteOutcome::Unknown
        )
    });
    assert!(
        has_axis0_write,
        "FashionStar RT short write must record Unknown for axis 0 (not silent, not Sent): {pending:?}"
    );
    let _ = drv.end_release();
    rt.flush_and_drain_sync();
    assert!(
        hub.snapshot().ring.interval_unverifiable,
        "FashionStar RT short write Unknown must mark interval unverifiable"
    );
}

/// R2 Test 3: Legacy FashionStar and Legacy RobStride enable paths must NOT stage `WriteKind::Enable`
/// (no double counting) and must record `Unknown` only, marking the interval unverifiable.
#[test]
fn pr4a_r2_legacy_fashionstar_and_robstride_record_unknown_only_no_double_count() {
    use armd::driver::FashionStarArmDriver;

    struct FsLegacySer { clock: Arc<MockClock>, fail_on_write: usize, writes: usize }
    impl Transport for FsLegacySer {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
            self.writes += 1;
            if self.fail_on_write > 0 && self.writes == self.fail_on_write {
                return Err(TransportError::Io(std::io::Error::other("injected legacy fs err")));
            }
            Ok(())
        }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    struct RsLegacyCan { clock: Arc<MockClock>, fail_on_tx: usize, txs: usize }
    impl CanTransport for RsLegacyCan {
        fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
            self.txs += 1;
            if self.fail_on_tx > 0 && self.txs == self.fail_on_tx {
                return Err(TransportError::Io(std::io::Error::other("injected legacy rs err")));
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    for fail_at in [0usize, 2usize] {
        // Legacy FashionStar
        {
            let clock = Arc::new(MockClock::new());
            let mut drv = FashionStarArmDriver::new(
                FsLegacySer { clock: clock.clone(), fail_on_write: fail_at, writes: 0 },
                vec![1, 2],
            );
            drv.set_shadow_enabled(true);
            let cfg = build_dm_config(true);
            let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::FashionStar, true, Some(clock.clone()));
            let res = drv.begin_torque(true);
            assert_eq!(res.is_ok(), fail_at == 0);
            // Structural single-source check: legacy FS must NOT stage WriteKind::Enable!
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let (n, _) = drv.drain_shadow_observations(&mut buf);
            let staged_en = buf[..n].iter().flatten().filter(|o| {
                matches!(o, ShadowDriverObs::WriteResult { kind: WriteKind::Enable, .. })
            }).count();
            assert_eq!(staged_en, 0, "legacy FashionStar must not stage WriteKind::Enable (double-count hazard)");
            assert_eq!(drv.shadow_ext().unwrap().enable_dispatched_mask(), 0, "legacy FashionStar must not report Sent mask");
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &res, 2, clock.now());
            rt.flush_and_drain_sync();
            assert!(hub.snapshot().ring.interval_unverifiable, "legacy FashionStar fail_at={fail_at} must mark interval unverifiable");
        }

        // Legacy RobStride
        {
            let clock = Arc::new(MockClock::new());
            let mut drv = RobStrideArmDriver::new(
                RsLegacyCan { clock: clock.clone(), fail_on_tx: fail_at, txs: 0 },
                vec![1, 2],
            );
            drv.set_shadow_enabled(true);
            let cfg = build_dm_config(true);
            let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::RobStride, true, Some(clock.clone()));
            let res = drv.begin_torque(true);
            assert_eq!(res.is_ok(), fail_at == 0);
            let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
            let (n, _) = drv.drain_shadow_observations(&mut buf);
            let staged_en = buf[..n].iter().flatten().filter(|o| {
                matches!(o, ShadowDriverObs::WriteResult { kind: WriteKind::Enable, .. })
            }).count();
            assert_eq!(staged_en, 0, "legacy RobStride must not stage WriteKind::Enable");
            assert_eq!(drv.shadow_ext().unwrap().enable_dispatched_mask(), 0, "legacy RobStride must not report Sent mask");
            rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &res, 2, clock.now());
            rt.flush_and_drain_sync();
            assert!(hub.snapshot().ring.interval_unverifiable, "legacy RobStride fail_at={fail_at} must mark interval unverifiable");
        }
    }
}

/// R2 Test 4: Single-source mutual exclusion — `SimArmDriver` (`stages_own_write_results() == true`)
/// must expose zero post-call enable masks even while an enable handshake is pending.
#[test]
fn pr4a_r2_single_source_sim_exposes_zero_post_call_mask() {
    use armd::driver::TorqueProgress;
    use armd::sim_driver::{SimArmDriver, SimCommand, SimMode, SimState};
    use std::net::UdpSocket;

    let peer = UdpSocket::bind("127.0.0.1:0").expect("bind udp peer");
    peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let addr = peer.local_addr().unwrap().to_string();
    let dof = 3usize;
    let mut sim = std::thread::scope(|scope| {
        let responder = scope.spawn(|| {
            let mut packet = [0u8; 4096];
            let (hello, driver_addr) = loop {
                let (n, driver_addr) = peer.recv_from(&mut packet).unwrap();
                let msg: SimCommand = serde_json::from_slice(&packet[..n]).unwrap();
                if msg.kind == "hello" {
                    break (msg, driver_addr);
                }
            };
            let state = SimState {
                v: 2,
                kind: "state".into(),
                session: 42,
                writer_id: 1,
                hello_nonce: Some(hello.seq),
                seq: 1,
                applied_seq: 0,
                enable_seq: 0,
                modes: vec![SimMode::PosVel; dof],
                mode_seq: vec![0; dof],
                enabled: false,
                q: vec![0.0; dof],
                dq: vec![0.0; dof],
                tau: vec![0.0; dof],
                temp: vec![30.0; dof],
                loads: None,
                t: 0.0,
            };
            peer.send_to(&serde_json::to_vec(&state).unwrap(), driver_addr).unwrap();
        });
        let drv = SimArmDriver::connect(&addr, dof).expect("connect sim");
        responder.join().unwrap();
        drv
    });
    sim.set_shadow_enabled(true);
    assert!(sim.shadow_ext().unwrap().stages_own_write_results());
    let res = sim.begin_torque_budgeted(true, 16);
    assert!(matches!(res, Ok(TorqueProgress::Pending { .. })));
    assert_eq!(
        sim.shadow_ext().unwrap().enable_dispatched_mask(),
        0,
        "SimArmDriver (stages_own_write_results()==true) must never expose post-call enable_dispatched_mask"
    );
    assert_eq!(sim.shadow_ext().unwrap().enable_unproven_mask(), 0);
    assert_eq!(sim.shadow_ext().unwrap().enable_attempt_id(), 0);
}
