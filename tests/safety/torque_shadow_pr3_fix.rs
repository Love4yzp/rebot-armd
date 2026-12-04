// TQ-PR3 review-fix regression tests (B2, S1, S2, S3, S4).
// Included from `tests/safety/torque_shadow.rs`.

/// B2: Shadow release taps must add ZERO extra clock reads per release (shadow on vs off)
/// on both Feetech RT (with `RestPoseEnvelope`) and RobStride RT (with `RestPoseEnvelope`).
#[test]
fn pr3_fix_b2_zero_extra_clock_reads_per_release_shadow_on_vs_off() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{RestPoseEnvelope, StoppedDisableGate};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::protocol::robstride as rs_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::transport::{BoundedIoError, CanFrame, CanRxTime, CanTransport, DriverClock, Transport, TransportError};
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

    struct CountingClock {
        inner: Arc<MockClock>,
        reads: Arc<AtomicU64>,
    }
    impl CountingClock {
        fn new(inner: Arc<MockClock>) -> Self {
            Self {
                inner,
                reads: Arc::new(AtomicU64::new(0)),
            }
        }
        fn count(&self) -> u64 {
            self.reads.load(Ordering::Relaxed)
        }
    }
    impl DriverClock for CountingClock {
        fn clock_id(&self) -> u64 {
            self.inner.clock_id()
        }
        fn now(&self) -> Instant {
            self.reads.fetch_add(1, Ordering::Relaxed);
            self.inner.now()
        }
        fn sleep(&self, dur: Duration) {
            self.inner.sleep(dur);
        }
        fn yield_now(&self) {
            self.inner.yield_now();
        }
    }

    struct FeetechCountingBus {
        clock: Arc<CountingClock>,
        rx: VecDeque<u8>,
    }
    impl FeetechCountingBus {
        fn handle_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for FeetechCountingBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 {
                return Err(TransportError::WouldBlock);
            }
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_bounded_io(&self) -> bool {
            true
        }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), BoundedIoError> {
            self.handle_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(
            &mut self,
            d: &[u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<(), BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    let run_feetech = |shadow_on: bool| -> u64 {
        let base = Arc::new(MockClock::new());
        let clock = Arc::new(CountingClock::new(base.clone()));
        let cfg = build_feetech_6dof_config(shadow_on);
        let mut drv = FeetechArmDriver::new(
            FeetechCountingBus {
                clock: clock.clone(),
                rx: VecDeque::new(),
            },
            vec![1, 2, 3, 4, 5, 6],
        )
        .with_tx_echo(Some(false))
        .with_calibrated(true);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
        let mut arm_joints = [0; MAX_DOF];
        for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
            *slot = i;
        }
        drv.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 6,
            rest_positions: [0.0; MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
        env.has_resting_pose = true;
        env.policy_valid = true;
        env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
        env.arm_joints_len = 6;
        env.rest_positions.fill(0.0);
        env.position_tolerances.fill(0.05);
        env.max_velocities.fill(0.5);
        env.max_total_deviation = 0.2;
        drv.set_rest_envelope(env);
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(shadow_on);

        let (mut rt, _hub) = ShadowRuntime::new_with_hub(
            &cfg,
            shadow_on,
            VendorKind::Feetech,
            true,
            Some(clock.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(ShadowOwner::Executor);

        let mut states = vec![JointState::default(); 6];
        let mut scratch = Vec::with_capacity(6);
        let start_reads = clock.count();
        for seq in 1..=10u64 {
            base.advance(Duration::from_millis(20));
            let release_now = base.now();
            let cutoff = release_now + Duration::from_millis(10);
            if rt.is_enabled() {
                rt.enqueue_at(
                    release_now,
                    ShadowInputKind::Release {
                        release_seq: seq,
                        live_intent: TorqueIntent::On,
                        live_is_torqued: true,
                        live_stopped: true,
                    },
                );
            }
            drv.begin_release(ReleaseIo {
                release_seq: seq,
                tx_cutoff: cutoff,
                rx_remaining: 64,
                tx_remaining: 16,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
            let _ = drv.service_post_output();
            let _ = drv.read_cached_joint_states_into(&mut states);
            if rt.is_enabled() {
                rt.tap_driver_read_post_call(&mut drv, &states, 6);
                rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::On, true, true);
            }
            let _ = drv.end_release();
        }
        clock.count() - start_reads
    };

    let ft_off = run_feetech(false);
    let ft_on = run_feetech(true);
    eprintln!("B2 clock reads (Feetech 10 releases): shadow_off={ft_off} shadow_on={ft_on}");
    assert_eq!(
        ft_on, ft_off,
        "Feetech release path with shadow=true must perform 0 extra clock reads (off={ft_off}, on={ft_on})"
    );

    // RobStride RT with RestPoseEnvelope enabled.
    struct RsCountingCan {
        clock: Arc<CountingClock>,
        base: Arc<MockClock>,
        rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    }
    impl CanTransport for RsCountingCan {
        fn transmit(&mut self, _: &CanFrame) -> Result<(), TransportError> {
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.receive_with_rx_time().map(|(f, _)| f)
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.rx.pop_front().ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn rx_clock_sample(&self) -> Option<armd::transport::RxClockSample> {
            Some(armd::transport::RxClockSample {
                rx_now: CanRxTime::Monotonic(self.base.now()),
                realtime_minus_monotonic_ns: None,
            })
        }
        fn supports_nonblocking_rt(&self) -> bool {
            true
        }
        fn supports_bounded_flush(&self) -> bool {
            true
        }
        fn flush_is_noop(&self) -> bool {
            true
        }
    }

    let run_robstride = |shadow_on: bool| -> u64 {
        let base = Arc::new(MockClock::new());
        let clock = Arc::new(CountingClock::new(base.clone()));
        let mut cfg = ArmConfig::default();
        cfg.profile_id = Some("rs_b2".into());
        cfg.dof = 2;
        cfg.joint_names = vec!["j1".into(), "j2".into()];
        cfg.torque_shadow_enabled = shadow_on;
        cfg.resting_pose = Some(armd::model::RestingPosePolicy {
            positions: Some(vec![0.0; 2]),
            ..armd::model::RestingPosePolicy::rebot_dm()
        });
        let can = RsCountingCan {
            clock: clock.clone(),
            base: base.clone(),
            rx: VecDeque::new(),
        };
        let mut drv = armd::driver::RobStrideArmDriver::new(can, vec![1, 2]);
        let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
        env.has_resting_pose = true;
        env.policy_valid = true;
        env.arm_joints[..2].copy_from_slice(&[0, 1]);
        env.arm_joints_len = 2;
        env.rest_positions.fill(0.0);
        env.position_tolerances.fill(0.05);
        env.max_velocities.fill(0.5);
        env.max_total_deviation = 0.2;
        drv.set_rest_envelope(env);
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(shadow_on);

        let (mut rt, _hub) = ShadowRuntime::new_with_hub(
            &cfg,
            shadow_on,
            VendorKind::RobStride,
            true,
            Some(clock.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(ShadowOwner::Executor);

        let mut states = vec![JointState::default(); 2];
        let mut scratch = Vec::with_capacity(2);
        let start_reads = clock.count();
        for seq in 1..=10u64 {
            base.advance(Duration::from_millis(20));
            let release_now = base.now();
            let cutoff = release_now + Duration::from_millis(10);
            for mid in [1u8, 2u8] {
                let fb_id = rs_wire::build_feedback_extended_id(0, mid, 0xFD);
                let data = [0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x01, 0x2C];
                let frame = CanFrame::new_extended(fb_id, &data).unwrap();
                drv.can_mut()
                    .rx
                    .push_back((frame, Some(CanRxTime::Monotonic(release_now))));
            }
            if rt.is_enabled() {
                rt.enqueue_at(
                    release_now,
                    ShadowInputKind::Release {
                        release_seq: seq,
                        live_intent: TorqueIntent::On,
                        live_is_torqued: true,
                        live_stopped: true,
                    },
                );
            }
            drv.begin_release(ReleaseIo {
                release_seq: seq,
                tx_cutoff: cutoff,
                rx_remaining: 32,
                tx_remaining: 16,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 32);
            let _ = drv.service_post_output();
            if rt.is_enabled() {
                rt.tap_driver_read_post_call(&mut drv, &states, 2);
                rt.tap_driver_post_output_post_call(&drv, &mut scratch, 2, TorqueIntent::On, true, true);
            }
            let _ = drv.end_release();
        }
        clock.count() - start_reads
    };

    let rs_off = run_robstride(false);
    let rs_on = run_robstride(true);
    eprintln!("B2 clock reads (RobStride 10 releases): shadow_off={rs_off} shadow_on={rs_on}");
    assert_eq!(
        rs_on, rs_off,
        "RobStride release path with shadow=true must perform 0 extra clock reads (off={rs_off}, on={rs_on})"
    );
}

/// S1: Partial Feetech disable packet (`Tx::Unproven` from `BoundedIoError::ShortWrite`) MUST NOT
/// be reported as `MotorWriteOutcome::Sent`; it must be tagged `proven=false`, tapped as
/// `MotorWriteOutcome::Ambiguous`, and leave reducer `physically_sent_off_mask == EMPTY`.
#[test]
fn pr3_fix_s1_unproven_feetech_disable_not_reported_as_sent() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{DisableKind, RestPoseEnvelope, StoppedDisableGate};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::transport::{BoundedIoError, DriverClock, Transport, TransportError};
    use std::sync::atomic::{AtomicBool, AtomicU64};

    struct PartialDisableBus {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        fail_torque_disable: bool,
    }
    impl PartialDisableBus {
        fn handle_read_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for PartialDisableBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_read_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_read_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 {
                return Err(TransportError::WouldBlock);
            }
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_bounded_io(&self) -> bool {
            true
        }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), BoundedIoError> {
            // Feetech torque-enable register write (INST_WRITE / INST_SYNC_WRITE to REG_TORQUE_ENABLE = 0x28).
            let is_torque_write = d.len() >= 7
                && d[0] == 0xFF
                && d[1] == 0xFF
                && (d[4] == ft_wire::INST_WRITE || d[4] == ft_wire::INST_SYNC_WRITE)
                && d[5] == ft_wire::REG_TORQUE_ENABLE;
            if self.fail_torque_disable && is_torque_write {
                return Err(BoundedIoError::ShortWrite { written: 3 });
            }
            self.handle_read_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(
            &mut self,
            d: &[u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<(), BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(
        PartialDisableBus {
            clock: clock.clone(),
            rx: VecDeque::new(),
            fail_torque_disable: true,
        },
        vec![1, 2, 3, 4, 5, 6],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    let mut arm_joints = [0; MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    env.arm_joints_len = 6;
    env.rest_positions.fill(0.0);
    env.position_tolerances.fill(0.05);
    env.max_velocities.fill(0.5);
    env.max_total_deviation = 0.2;
    drv.set_rest_envelope(env);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let (mut rt, _hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );

    let mut states = vec![JointState::default(); 6];
    let mut scratch = Vec::with_capacity(6);
    for seq in 1..=4u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        rt.enqueue_at(
            now,
            ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 16,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 6);
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
    }

    // Request disable; `service_post_output()` hits `ShortWrite { written: 3 }` -> `Tx::Unproven`.
    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    let cutoff = started_at + Duration::from_millis(12);
    rt.enqueue_at(
        started_at,
        ShadowInputKind::Release {
            release_seq: 5,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        },
    );
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 16,
    });
    drv.tx_ext_mut().unwrap().set_disable_authority(None, None);
    drv.tx_ext_mut().unwrap().set_requested_disable_context(Some(
        armd::driver::ext::RequestedDisableContext {
            key: armd::driver::ext::RequestedDisableOpKey {
                owner_generation: 1,
                op_seq: 1,
            },
            attempt_id: 1,
            logical_started_at: started_at,
            attempt_started_at: started_at,
            owner_epoch: 0,
            lease_gen: None,
            stop_gen: Some(0),
            park: None,
        },
    ));
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64);
    assert!(res.is_ok(), "begin_disable_torque_budgeted failed: {res:?}");
    rt.enqueue_at(
        started_at,
        ShadowInputKind::DisableRequest {
            live_op_id: 10,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );
    rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::DisableRequested, prev, &res, 6);
    let _ = drv.service_post_output();

    // Direct driver shadow history check: partial-packet disable MUST be recorded with `proven == false`.
    let mut dispatches = [None; 8];
    let (n, _seq, _dropped) = drv
        .shadow_ext()
        .unwrap()
        .copy_disable_dispatches_since(0, &mut dispatches);
    assert!(
        n >= 1,
        "partial-packet Unproven disable must be recorded in shadow dispatch history"
    );
    assert!(
        dispatches[..n]
            .iter()
            .all(|d| d.is_some_and(|item| !item.proven)),
        "partial-packet Tx::Unproven disable must have proven=false: {:?}",
        &dispatches[..n]
    );

    // Tap post-output into shadow runtime -> reducer must receive `Ambiguous`, NEVER `Sent`!
    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::Off, false, true);
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    let st = rt.state().expect("enabled shadow state");
    assert_eq!(
        st.groups[0].physically_sent_off_mask,
        ChannelMask::EMPTY,
        "Tx::Unproven partial disable must NOT mark any axis as physically Sent: {:?}",
        st.groups[0]
    );
    assert_eq!(
        st.groups[0].torque_intent,
        TorqueIntent::Off,
        "Ambiguous disable must still commit TorqueIntent::Off fail-closed"
    );
}

/// S2: Exact live enable window propagated per attempt (`750 ms` for Feetech qualification,
/// `500 ms` for non-qualification). Confirmation at 760 ms on qualification expires in both live
/// and reducer (agree); confirmation at 600 ms on non-qualification expires in both (agree).
#[test]
fn pr3_fix_s2_exact_enable_deadline_qualification_750ms_and_non_qual_500ms() {
    use armd::torque::pr3_model::FEETECH_QUALIFICATION_ENABLE_DEADLINE_US;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use armd::torque::DEFAULT_ENABLE_DEADLINE_US;
    use armd::transport::MockTransport;

    // 1. Verify driver `ShadowExt::shadow_enable_window()` returns exact live windows.
    let qual_drv = FeetechArmDriver::new(MockTransport::new(), vec![1, 2, 3, 4, 5, 6])
        .with_feetech_qualification();
    let non_qual_drv = FeetechArmDriver::new(MockTransport::new(), vec![1, 2, 3, 4, 5, 6]);
    assert_eq!(
        qual_drv.shadow_ext().unwrap().shadow_enable_window(),
        Some(Duration::from_millis(750))
    );
    assert_eq!(
        non_qual_drv.shadow_ext().unwrap().shadow_enable_window(),
        Some(Duration::from_millis(500))
    );
    assert_eq!(FEETECH_QUALIFICATION_ENABLE_DEADLINE_US, 750_000);
    assert_eq!(DEFAULT_ENABLE_DEADLINE_US, 500_000);

    let full_mask = ChannelMask::from_count(6);
    let cfg = build_feetech_6dof_config(true);

    // 2. Qualification (750 ms): arrival at 760 ms expires in both live and reducer -> 0 divergences!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        let win_us = qual_drv
            .shadow_ext()
            .unwrap()
            .shadow_enable_window()
            .map(|d| d.as_micros() as u64);
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id: 1,
            enable_window_us: win_us,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        // 38 * 20 ms = 760 ms (> 750 ms).
        for seq in 1..=38u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue(ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            });
        }
        // Live reports expiry (`HandshakeOutcome::Failed`) at 760 ms; reducer already expired at 750 ms.
        rt.enqueue(ShadowInputKind::HandshakeResult {
            live_op_id: 1,
            confirmed_mask: ChannelMask::EMPTY,
            outcome: HandshakeOutcome::Failed,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.last_state.drive_state,
            DriveState::FailedHold,
            "760 ms on 750 ms qualification enable must expire to FailedHold"
        );
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "live + reducer must agree on 760 ms qualification expiry: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::HandshakeResult)
                .status,
            EventKindCoverageStatus::Agrees
        );
    }

    // 3. Non-qualification (500 ms): arrival at 600 ms expires in both live and reducer -> 0 divergences!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        let win_us = non_qual_drv
            .shadow_ext()
            .unwrap()
            .shadow_enable_window()
            .map(|d| d.as_micros() as u64);
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id: 2,
            enable_window_us: win_us,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        // 30 * 20 ms = 600 ms (> 500 ms).
        for seq in 1..=30u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue(ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            });
        }
        rt.enqueue(ShadowInputKind::HandshakeResult {
            live_op_id: 2,
            confirmed_mask: ChannelMask::EMPTY,
            outcome: HandshakeOutcome::Failed,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.last_state.drive_state,
            DriveState::FailedHold,
            "600 ms on 500 ms non-qualification enable must expire to FailedHold"
        );
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "live + reducer must agree on 600 ms non-qualification expiry: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::HandshakeResult)
                .status,
            EventKindCoverageStatus::Agrees
        );
    }

    // 4. Positive control: 740 ms (< 750 ms) on qualification confirms cleanly without expiry!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id: 3,
            enable_window_us: Some(FEETECH_QUALIFICATION_ENABLE_DEADLINE_US),
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        for seq in 1..=37u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue(ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            });
        }
        rt.enqueue(ShadowInputKind::HandshakeResult {
            live_op_id: 3,
            confirmed_mask: full_mask,
            outcome: HandshakeOutcome::Confirmed,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(snap.last_state.drive_state, DriveState::OperationEnabled);
        assert_eq!(snap.unexplained_divergences_total, 0);
    }

    // 5. Negative control: 600 ms non-qualification where live erroneously claims Confirmed MUST diverge!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        let win_us = non_qual_drv
            .shadow_ext()
            .unwrap()
            .shadow_enable_window()
            .map(|d| d.as_micros() as u64);
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id: 4,
            enable_window_us: win_us,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: false,
            live_stopped: true,
        });
        for seq in 1..=30u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue(ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            });
        }
        rt.enqueue(ShadowInputKind::HandshakeResult {
            live_op_id: 4,
            confirmed_mask: full_mask,
            outcome: HandshakeOutcome::Confirmed,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::HandshakeResult)
                .unexplained,
            1,
            "live claiming Confirmed at 600ms on 500ms non-qualification enable must diverge: {snap:?}"
        );
    }
}

/// S3: Stop / StopLeaseLoss parity while live is `SafetyState::Moving` (`live_stopped == false`):
/// (a) settles out of `Moving` within bound (`<= 3` ticks and `<= 100 ms`) -> `Agrees` (0 unexplained),
/// (b) never settles past bound -> real `OutcomeRefusalMismatch` divergence (`Diverged`),
/// (c) same never-settles check for `StopLeaseLoss`.
#[test]
fn pr3_fix_s3_stop_parity_deferred_settle_within_bound_and_never_settles() {
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};

    let cfg = build_feetech_6dof_config(true);

    // (a) Settles on tick 2 (40 ms <= 100 ms, 2 <= 3 ticks) -> Agrees!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        rt.reinit_for_driver_synced(
            &cfg,
            VendorKind::Feetech,
            Some(clock.clone()),
            armd::torque::shadow::LiveBootSync {
                live_is_torqued: true,
                live_stopped: false,
                ..Default::default()
            },
        );
        rt.enqueue(ShadowInputKind::Stop {
            kind: StopKind::Stop,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        // Tick 1: still Moving.
        clock.advance(Duration::from_millis(20));
        rt.enqueue(ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        // Tick 2: leaves Moving (`live_stopped: true`).
        clock.advance(Duration::from_millis(20));
        rt.enqueue(ShadowInputKind::Release {
            release_seq: 2,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "Stop settling within 2 ticks / 40 ms must agree: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind.get(ShadowEventKind::Stop).status,
            EventKindCoverageStatus::Agrees
        );
    }

    // (b) Stop where live NEVER leaves Moving past bound (4 ticks / 80 ms > 3 ticks) -> Diverged!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        rt.reinit_for_driver_synced(
            &cfg,
            VendorKind::Feetech,
            Some(clock.clone()),
            armd::torque::shadow::LiveBootSync {
                live_is_torqued: true,
                live_stopped: false,
                ..Default::default()
            },
        );
        rt.enqueue(ShadowInputKind::Stop {
            kind: StopKind::Stop,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        for seq in 1..=4u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue(ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            });
        }
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.comparisons_by_kind.get(ShadowEventKind::Stop).unexplained,
            1,
            "Stop that never settles out of Moving must emit a divergence: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind.get(ShadowEventKind::Stop).status,
            EventKindCoverageStatus::Diverged
        );
        assert!(snap.recent_divergences.iter().any(|d| {
            d.event_kind == Some(ShadowEventKind::Stop)
                && d.category == DivergenceCategory::OutcomeRefusalMismatch
                && d.detail.contains("remained Moving")
        }));
    }

    // (c) StopLeaseLoss where live NEVER leaves Moving past 100 ms bound -> Diverged!
    {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        rt.reinit_for_driver_synced(
            &cfg,
            VendorKind::Feetech,
            Some(clock.clone()),
            armd::torque::shadow::LiveBootSync {
                live_is_torqued: true,
                live_stopped: false,
                ..Default::default()
            },
        );
        rt.enqueue(ShadowInputKind::Stop {
            kind: StopKind::LeaseLoss,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        // Single 120 ms tick (> 100 ms bound) still Moving.
        clock.advance(Duration::from_millis(120));
        rt.enqueue(ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::StopLeaseLoss)
                .unexplained,
            1,
            "StopLeaseLoss still Moving after 120 ms must emit a divergence: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::StopLeaseLoss)
                .status,
            EventKindCoverageStatus::Diverged
        );
    }

    // (d) End-to-end SupervisorInner + ReleaseFixture with active SafetyState::Moving that NEVER settles!
    {
        use armd::rt_core::ops::VirtualClock;
        use armd::torque::shadow::ShadowStopCause;

        let mut dm_cfg = build_dm_config(true);
        dm_cfg.damiao_gripper = None;
        let clock = Arc::new(MockClock::new());
        let bus = FakeCan::new(clock.clone());
        let drv = build_dm_driver(bus.clone(), &dm_cfg);
        let mut inner = SupervisorInner::new(dm_cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        inner.test_set_torque_shadow_owner(ShadowOwner::Executor);

        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
            inner,
            BootId(304),
            Capacities {
                commands: 8,
                plans: 1,
                replies: 32,
            },
            VirtualClock::starting_at(clock.now()),
        );
        let auth = Authority {
            lease_generation: 0,
            epoch: fx.core.safety.epoch_id(),
            stop_generation: fx.core.current_stop_gen(),
            config_revision: 0,
            parent_generation: 0,
        };
        broker
            .submit(
                ClientId(1),
                1,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        for _ in 0..16 {
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let _ = fx.step_with_clock(|| clock.now());
            if fx.core.is_torqued {
                break;
            }
        }
        assert!(fx.core.is_torqued);

        // Enter active motion and issue Stop while live remains stuck in SafetyState::Moving
        // across 4 control releases (> STOP_SETTLE_MAX_TICKS = 3).
        fx.core.safety.mark_motion_started().expect("enter Moving");
        fx.core.test_record_user_stop_for(ShadowStopCause::UserStop, 1);
        for _ in 0..4 {
            let _ = fx.core.safety.mark_motion_started();
            clock.advance(Duration::from_millis(20));
            bus.with(|s| {
                s.set_pose(&[0.0; 7]);
                s.push_all_feedback();
            });
            let _ = fx.step_with_clock(|| clock.now());
        }
        fx.core.test_flush_and_drain_torque_shadow();
        let diag = fx.core.torque_shadow_diagnostics();
        assert_eq!(
            diag.comparisons_by_kind.get(ShadowEventKind::Stop).unexplained,
            1,
            "Supervisor active SafetyState::Moving never settling past 3 ticks must diverge: {diag:?}"
        );
        assert_eq!(
            diag.comparisons_by_kind.get(ShadowEventKind::Stop).status,
            EventKindCoverageStatus::Diverged
        );
    }
}

/// S4: Single-repeat 2-axis disable where axis 0 sends (`Sent`) and axis 1 defers twice
/// (`Deferred` in tick 1 and all-deferred `WriteResult` in ticks 2 & 3) and NEVER sends.
/// The comparator MUST NOT clear `pending_disable` on the all-deferred retries and MUST fire an
/// unfulfilled-dispatch (`ExtraAction`) divergence for recipient `0x2`.
#[test]
fn pr3_fix_s4_partial_disable_second_axis_defers_twice_never_sends_diverges() {
    use armd::torque::MAX_CHANNELS;

    let mut cfg = ArmConfig::default();
    cfg.profile_id = Some("ft_2dof_s4".into());
    cfg.dof = 2;
    cfg.joint_names = vec!["j1".into(), "j2".into()];
    cfg.torque_shadow_enabled = true;
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0; 2]),
        ..armd::model::RestingPosePolicy::rebot_dm()
    });
    cfg.rest_pose_tolerance_rad = 0.05;

    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );

    // K=3 causal rest samples to satisfy rest gate for DisableRequest.
    let mut sample_id = 0u64;
    for seq in 1..=3u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        rt.enqueue_at(
            now,
            ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        for ch in 0..2u8 {
            sample_id += 1;
            rt.enqueue_at(
                now,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: ch,
                    sample_id,
                    stamp: RxStampKind::Valid {
                        rx_at: now,
                        drift_ns: 0,
                        live_post_settle: true,
                    },
                    decode_now: now,
                    position_rad: 0.0,
                    velocity_rad_s: Some(0.0),
                    temperature_c: Some(30.0),
                    reported_enabled: Some(true),
                    correlated_after_write_done: Some(now),
                    poll_issued: Some(now),
                    provenance: EvidenceProvenance::HardwareCausal,
                }),
            );
        }
    }

    // Request disable -> reducer emits DisableAction for recipients {0, 1} (`0x3`).
    clock.advance(Duration::from_millis(20));
    let req_at = clock.now();
    rt.enqueue_at(
        req_at,
        ShadowInputKind::DisableRequest {
            live_op_id: 1,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );

    // Tick 1: axis 0 Sent, axis 1 Deferred.
    let mut outcomes_partial = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    outcomes_partial[0] = MotorWriteOutcome::Sent;
    outcomes_partial[1] = MotorWriteOutcome::Deferred;
    rt.enqueue_at(
        req_at,
        ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            device: 0,
            kind: WriteKind::DisableRequested,
            write_done: req_at,
            now: req_at,
            target_mask: ChannelMask::from_count(2),
            outcomes: outcomes_partial,
            ambiguous_gap: false,
        }),
    );

    // Tick 2 & Tick 3: axis 1 defers TWICE with all-deferred WriteResults and never sends!
    let mut outcomes_axis1_deferred = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    outcomes_axis1_deferred[1] = MotorWriteOutcome::Deferred;
    for retry_i in 0..2u64 {
        clock.advance(Duration::from_millis(20));
        let t = clock.now();
        rt.enqueue_at(
            t,
            ShadowInputKind::Release {
                release_seq: 4 + retry_i,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.enqueue_at(
            t,
            ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                device: 0,
                kind: WriteKind::DisableRequested,
                write_done: t,
                now: t,
                target_mask: ChannelMask::bit(1),
                outcomes: outcomes_axis1_deferred,
                ambiguous_gap: false,
            }),
        );
    }

    // Advance past the 1000 ms disable deadline without ever sending axis 1.
    clock.advance(Duration::from_millis(1100));
    let expired_at = clock.now();
    rt.enqueue_at(
        expired_at,
        ShadowInputKind::Release {
            release_seq: 6,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );
    rt.flush_and_drain_sync();

    let snap = hub.snapshot();
    assert!(
        snap.unexplained_divergences_total >= 1,
        "axis 1 deferring twice and never sending must fire an unfulfilled-dispatch divergence: {snap:?}"
    );
    assert!(
        snap.recent_divergences.iter().any(|d| {
            d.category == DivergenceCategory::ExtraAction
                && d.detail.contains("unfulfilled for recipients 0x2")
        }),
        "expected ExtraAction unfulfilled-dispatch divergence for recipient 0x2, got: {:?}",
        snap.recent_divergences
    );
}
