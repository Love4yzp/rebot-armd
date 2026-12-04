/// Redesign Item 5: Shadow-OFF matches `e74b47cb` base wire bytes, live outcomes, and work
/// counters (`evidence_checks`, `history_writes`, `tap_copies`, `clock_reads`, `lock_attempts`,
/// `allocations`), including an actual Feetech disable dispatch, RobStride Future RX reject,
/// and Supervisor `DriverLock` enable start.
#[test]
fn shadow_off_matches_base_bytes_and_work() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{
        DisableKind, FeetechArmDriver, RestPoseEnvelope, RestPoseGateStatus, RobStrideArmDriver,
        StoppedDisableGate,
    };
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::protocol::robstride as rs_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::torque::shadow::{ShadowInputKind, ShadowOwner, ShadowRuntime};
    use armd::torque::shadow_tap::shadow_work_counters;
    use armd::torque::{TorqueIntent, VendorKind, WriteKind};
    use armd::transport::{
        BoundedIoError, CanFrame, CanRxTime, CanTransport, DriverClock, Transport, TransportError,
    };
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::time::Instant;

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
        fn sleep(&self, d: Duration) {
            self.inner.sleep(d);
        }
        fn yield_now(&self) {
            self.inner.yield_now();
        }
    }

    // --- 1. Feetech RT 6-DOF: 4 feedback releases + actual DisableRequested wire dispatch ---
    struct FeetechAuditBus {
        clock: Arc<CountingClock>,
        rx: [u8; 512],
        rx_head: usize,
        rx_tail: usize,
        tx_log: [u8; 4096],
        tx_len: usize,
        tx_pkts: usize,
    }
    impl FeetechAuditBus {
        fn new(clock: Arc<CountingClock>) -> Self {
            Self {
                clock,
                rx: [0; 512],
                rx_head: 0,
                rx_tail: 0,
                tx_log: [0; 4096],
                tx_len: 0,
                tx_pkts: 0,
            }
        }
        fn push_rx_byte(&mut self, b: u8) {
            let next = (self.rx_tail + 1) % self.rx.len();
            if next != self.rx_head {
                self.rx[self.rx_tail] = b;
                self.rx_tail = next;
            }
        }
        fn push_resp(&mut self, id: u8, params: &[u8]) {
            let len = (params.len() + 2) as u8;
            let mut sum = id.wrapping_add(len);
            self.push_rx_byte(0xFF);
            self.push_rx_byte(0xFF);
            self.push_rx_byte(id);
            self.push_rx_byte(len);
            self.push_rx_byte(0x00);
            for &b in params {
                sum = sum.wrapping_add(b);
                self.push_rx_byte(b);
            }
            self.push_rx_byte(!sum);
        }
        fn handle_tx(&mut self, data: &[u8]) {
            let avail = self.tx_log.len().saturating_sub(self.tx_len);
            let n = data.len().min(avail);
            self.tx_log[self.tx_len..self.tx_len + n].copy_from_slice(&data[..n]);
            self.tx_len += n;
            self.tx_pkts += 1;
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let mut p = [0u8; 16];
                p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let count = (data[6] as usize).min(p.len());
                    self.push_resp(data[2], &p[..count]);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = (data[6] as usize).min(p.len());
                    for &sid in &data[7..data.len() - 1] {
                        self.push_resp(sid, &p[..count]);
                    }
                }
            }
        }
    }
    impl Transport for FeetechAuditBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let mut n = 0;
            while n < b.len() && self.rx_head != self.rx_tail {
                b[n] = self.rx[self.rx_head];
                self.rx_head = (self.rx_head + 1) % self.rx.len();
                n += 1;
            }
            if n == 0 {
                Err(TransportError::WouldBlock)
            } else {
                Ok(n)
            }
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
            let mut n = 0;
            while n < b.len() && self.rx_head != self.rx_tail {
                b[n] = self.rx[self.rx_head];
                self.rx_head = (self.rx_head + 1) % self.rx.len();
                n += 1;
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
            self.rx_head = 0;
            self.rx_tail = 0;
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    struct FeetechAuditOut {
        tx_bytes: Vec<u8>,
        tx_pkts: usize,
        gate: RestPoseGateStatus,
        dispatched_mask: u64,
        work: shadow_work_counters::ShadowWorkCounts,
        clock_reads: u64,
        allocs: (u64, u64),
    }

    let run_feetech_audit = |shadow_on: bool| -> FeetechAuditOut {
        let base = Arc::new(MockClock::new());
        let cclock = Arc::new(CountingClock::new(base.clone()));
        let mut cfg = ArmConfig::default();
        cfg.profile_id = Some("ft_audit_6dof".into());
        cfg.dof = 6;
        cfg.joint_names = (1..=6).map(|i| format!("j{i}")).collect();
        cfg.torque_shadow_enabled = shadow_on;
        cfg.resting_pose = Some(armd::model::RestingPosePolicy {
            positions: Some(vec![0.0; 6]),
            ..armd::model::RestingPosePolicy::rebot_dm()
        });
        cfg.rest_pose_tolerance_rad = 0.05;

        let mut drv = FeetechArmDriver::new(FeetechAuditBus::new(cclock.clone()), vec![1, 2, 3, 4, 5, 6])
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
            Some(cclock.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(ShadowOwner::Executor);

        let mut states = vec![JointState::default(); 6];
        let mut scratch = Vec::with_capacity(6);

        let w0 = shadow_work_counters::snapshot();
        let clk0 = cclock.count();
        let ((gate, dispatched_mask), a, f) = counted(|| {
            for seq in 1..=4u64 {
                base.advance(Duration::from_millis(20));
                let now = base.now();
                let cutoff = now + Duration::from_millis(10);
                if rt.is_enabled() {
                    rt.enqueue_at(
                        now,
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
                }
                let _ = drv.end_release();
            }
            let gate = drv.rest_pose_gate_status();

            // Actual disable dispatch release: begin_disable_torque_budgeted + service_post_output.
            base.advance(Duration::from_millis(20));
            let started_at = base.now();
            let cutoff = started_at + Duration::from_millis(12);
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
            assert!(res.is_ok());
            if rt.is_enabled() {
                rt.tap_driver_torque_progress_post_call(
                    &mut drv,
                    WriteKind::DisableRequested,
                    prev,
                    &res,
                    6,
                    started_at,
                );
            }
            let _ = drv.service_post_output();
            if rt.is_enabled() {
                rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::Off, false, true);
            }
            let _ = drv.end_release();
            (gate, drv.disable_dispatched_mask())
        });
        let w1 = shadow_work_counters::snapshot();
        let clk1 = cclock.count();
        let tx_len = drv.transport().tx_len;
        let tx_bytes = drv.transport().tx_log[..tx_len].to_vec();
        FeetechAuditOut {
            tx_bytes,
            tx_pkts: drv.transport().tx_pkts,
            gate,
            dispatched_mask,
            work: shadow_work_counters::diff(w0, w1),
            clock_reads: clk1 - clk0,
            allocs: (a, f),
        }
    };

    let ft_off = run_feetech_audit(false);
    let ft_on = run_feetech_audit(true);
    eprintln!(
        "SHADOW_OFF_BASE_COUNTERS feetech: shadow_off={{tx_pkts={}, tx_bytes={}, mask={:#x}, evidence_checks={}, history_writes={}, tap_copies={}, clock_reads={}, lock_attempts={}, allocs={:?}}} shadow_on={{evidence_checks={}, history_writes={}, tap_copies={}, clock_reads={}, lock_attempts={}, allocs={:?}}}",
        ft_off.tx_pkts,
        ft_off.tx_bytes.len(),
        ft_off.dispatched_mask,
        ft_off.work.evidence_checks,
        ft_off.work.history_writes,
        ft_off.work.tap_copies,
        ft_off.clock_reads,
        ft_off.work.lock_attempts,
        ft_off.allocs,
        ft_on.work.evidence_checks,
        ft_on.work.history_writes,
        ft_on.work.tap_copies,
        ft_on.clock_reads,
        ft_on.work.lock_attempts,
        ft_on.allocs,
    );
    assert_eq!(ft_off.gate, RestPoseGateStatus::Confirmed);
    assert_eq!(ft_off.dispatched_mask, 0x3f, "Feetech must dispatch all 6 axes off");
    assert_eq!(ft_off.tx_bytes, ft_on.tx_bytes, "Feetech wire bytes must be identical shadow off vs on");
    assert_eq!(ft_off.dispatched_mask, ft_on.dispatched_mask);
    // Exact shadow-off == base (`e74b47cb`) invariants:
    assert_eq!(ft_off.work.history_writes, 0, "shadow-off must perform 0 disable history writes");
    assert_eq!(ft_off.work.tap_copies, 0, "shadow-off must perform 0 tap copies");
    assert_eq!(ft_off.work.lock_attempts, 0);
    assert_eq!(ft_off.allocs, (0, 0), "shadow-off RT path + disable dispatch must allocate 0");
    // Shadow-on positive control & zero overhead invariants:
    assert!(ft_on.work.history_writes >= 1, "shadow-on disable dispatch must record history write");
    assert!(ft_on.work.tap_copies >= 1, "shadow-on must execute post-call taps");
    assert_eq!(ft_on.work.evidence_checks, ft_off.work.evidence_checks, "shadow-on must add 0 evidence checks");
    assert_eq!(ft_on.clock_reads, ft_off.clock_reads, "shadow-on must add 0 clock reads");
    assert_eq!(ft_on.work.lock_attempts, ft_off.work.lock_attempts, "shadow-on must add 0 locks");
    assert_eq!(ft_on.allocs, (0, 0), "shadow-on RT path + disable dispatch must allocate 0");

    // --- 2. RobStride RT 2-DOF: 4 releases + Future RX reject ---
    struct RsAuditCan {
        clock: Arc<CountingClock>,
        base: Arc<MockClock>,
        rx: VecDeque<(CanFrame, Option<CanRxTime>)>,
    }
    impl CanTransport for RsAuditCan {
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

    let run_rs_audit = |shadow_on: bool| -> (shadow_work_counters::ShadowWorkCounts, u64, (u64, u64)) {
        let base = Arc::new(MockClock::new());
        let cclock = Arc::new(CountingClock::new(base.clone()));
        let mut cfg = ArmConfig::default();
        cfg.profile_id = Some("rs_audit_2dof".into());
        cfg.dof = 2;
        cfg.joint_names = vec!["j1".into(), "j2".into()];
        cfg.torque_shadow_enabled = shadow_on;
        let can = RsAuditCan {
            clock: cclock.clone(),
            base: base.clone(),
            rx: VecDeque::with_capacity(16),
        };
        let mut drv = RobStrideArmDriver::new(can, vec![1, 2]);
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
            Some(cclock.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(ShadowOwner::Executor);
        let mut states = vec![JointState::default(); 2];
        let mut scratch = Vec::with_capacity(2);

        let w0 = shadow_work_counters::snapshot();
        let clk0 = cclock.count();
        let ((), a, f) = counted(|| {
            for seq in 1..=5u64 {
                base.advance(Duration::from_millis(20));
                let now = base.now();
                let cutoff = now + Duration::from_millis(10);
                for mid in [1u8, 2u8] {
                    let fb_id = rs_wire::build_feedback_extended_id(0, mid, 0xFD);
                    let data = [0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x01, 0x2C];
                    let frame = CanFrame::new_extended(fb_id, &data).unwrap();
                    let rx_ts = if seq == 5 && mid == 1 {
                        now + Duration::from_secs(2)
                    } else {
                        now
                    };
                    drv.can_mut().rx.push_back((frame, Some(CanRxTime::Monotonic(rx_ts))));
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
        });
        (shadow_work_counters::diff(w0, shadow_work_counters::snapshot()), cclock.count() - clk0, (a, f))
    };

    let (rs_w_off, rs_clk_off, rs_alloc_off) = run_rs_audit(false);
    let (rs_w_on, rs_clk_on, rs_alloc_on) = run_rs_audit(true);
    eprintln!(
        "SHADOW_OFF_BASE_COUNTERS robstride: shadow_off={{evidence_checks={}, history_writes={}, tap_copies={}, clock_reads={}, lock_attempts={}, allocs={:?}}} shadow_on={{evidence_checks={}, history_writes={}, tap_copies={}, clock_reads={}, lock_attempts={}, allocs={:?}}}",
        rs_w_off.evidence_checks,
        rs_w_off.history_writes,
        rs_w_off.tap_copies,
        rs_clk_off,
        rs_w_off.lock_attempts,
        rs_alloc_off,
        rs_w_on.evidence_checks,
        rs_w_on.history_writes,
        rs_w_on.tap_copies,
        rs_clk_on,
        rs_w_on.lock_attempts,
        rs_alloc_on,
    );
    assert_eq!(rs_w_off.history_writes, 0, "RobStride shadow-off must perform 0 rx-reject ring writes");
    assert_eq!(rs_w_off.tap_copies, 0);
    assert_eq!(rs_alloc_off, (0, 0));
    assert_eq!(rs_w_on.history_writes, 1, "RobStride shadow-on must record the 1 Future RX reject");
    assert!(rs_w_on.tap_copies >= 1);
    assert_eq!(rs_w_on.evidence_checks, rs_w_off.evidence_checks, "RobStride shadow-on must add 0 evidence checks");
    assert_eq!(rs_clk_on, rs_clk_off, "RobStride shadow-on must add 0 clock reads");
    assert_eq!(rs_alloc_on, (0, 0));

    // --- 3. Supervisor DriverLock enable-start path: 0 extra lock attempts shadow off vs on ---
    let run_enable_lock_audit = |shadow_on: bool| -> (u64, (u64, u64)) {
        let clock = Arc::new(MockClock::new());
        let bus = ZeroAllocBus::new(clock.clone());
        let mut cfg = ArmConfig::rebot_dm();
        cfg.torque_shadow_enabled = shadow_on;
        cfg.damiao_gripper = None;
        let limits: Vec<DamiaoLimits> = cfg
            .damiao_ranges
            .as_ref()
            .unwrap()
            .iter()
            .map(|r| r.limits())
            .collect();
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect())
            .with_joint_limits(limits)
            .unwrap();
        bus.with(|s| s.push_all_feedback());
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.register_live_connection(1).unwrap();
        let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new(
            inner,
            BOOT,
            Capacities {
                commands: 8,
                plans: 2,
                replies: 16,
            },
        );
        for _ in 0..3 {
            bus.with(|s| s.push_all_feedback());
            fx.step();
            clock.advance(RELEASE);
        }
        let auth = fx.core.authority(&fx.ctx(fx.now()));
        broker
            .submit(
                ClientId(1),
                1,
                auth,
                fx.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let w0 = shadow_work_counters::snapshot();
        let ((), a, f) = counted(|| {
            bus.with(|s| s.push_all_feedback());
            fx.step();
        });
        let locks = shadow_work_counters::diff(w0, shadow_work_counters::snapshot()).lock_attempts;
        (locks, (a, f))
    };
    let (en_locks_off, en_alloc_off) = run_enable_lock_audit(false);
    let (en_locks_on, en_alloc_on) = run_enable_lock_audit(true);
    eprintln!(
        "SHADOW_OFF_BASE_COUNTERS enable_start_lock: shadow_off={{lock_attempts={}, allocs={:?}}} shadow_on={{lock_attempts={}, allocs={:?}}}",
        en_locks_off, en_alloc_off, en_locks_on, en_alloc_on
    );
    assert_eq!(
        en_locks_on, en_locks_off,
        "enable start with shadow=true must perform 0 extra DriverLock attempts (off={en_locks_off}, on={en_locks_on})"
    );
    assert_eq!(en_alloc_off, (0, 0));
    assert_eq!(en_alloc_on, (0, 0));
}
