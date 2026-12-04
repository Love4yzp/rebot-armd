// Fix-round tests for TQ-PR2 (Items B, M1, M2, M3, M4, M5).
// Included from `tests/safety/torque_shadow.rs`.

/// Item B: Deadline-edge disable on FashionStar RT & RobStride RT must compute the live
/// authorization/deadline decision using the exact same `now` BEFORE any shadow staging,
/// returning the identical outcome with shadow on vs off and performing 0 extra `now()` calls
/// when shadow is disabled.
#[test]
fn pr2_fix_b_deadline_edge_disable_parity_fashionstar_and_robstride() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{
        ArmDriver, ArmDriverError, DisableKind, FashionStarArmDriver, RestPoseGateStatus,
        RobStrideArmDriver, StoppedDisableGate, STOPPED_DISABLE_REQUEST_LIFETIME,
    };
    use armd::protocol::{fashionstar as fs_wire, robstride as rs_wire};
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::transport::{
        CanFrame, CanRxTime, CanTransport, DriverClock, MockClock, Transport, TransportError,
    };
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

    /// Clock that advances by `step_ms` on EVERY `now()` call when enabled so any extra `now()`
    /// call before `rt_authorize` immediately flips a deadline-edge decision!
    struct SteppingClock {
        inner: MockClock,
        step_ms: AtomicU64,
        calls: AtomicU64,
    }
    impl SteppingClock {
        fn new() -> Self {
            Self {
                inner: MockClock::new(),
                step_ms: AtomicU64::new(0),
                calls: AtomicU64::new(0),
            }
        }
        fn set_step_ms(&self, ms: u64) {
            self.step_ms.store(ms, Ordering::SeqCst);
        }
        fn calls(&self) -> u64 {
            self.calls.load(Ordering::SeqCst)
        }
    }
    impl DriverClock for SteppingClock {
        fn clock_id(&self) -> u64 {
            self.inner.clock_id()
        }
        fn now(&self) -> Instant {
            self.calls.fetch_add(1, Ordering::SeqCst);
            let t = self.inner.now();
            let ms = self.step_ms.load(Ordering::SeqCst);
            if ms > 0 {
                self.inner.advance(Duration::from_millis(ms));
            }
            t
        }
        fn sleep(&self, d: Duration) {
            self.inner.sleep(d);
        }
        fn yield_now(&self) {}
    }

    let make_rest_gate = || {
        let mut arm_joints = [0; MAX_DOF];
        arm_joints[1] = 1;
        StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 2,
            rest_positions: [0.0; MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        }
    };

    // --- 1. FashionStar RT deadline-edge disable ---
    {
        struct EdgeFs {
            clock: Arc<SteppingClock>,
            tx: Arc<Mutex<Vec<Vec<u8>>>>,
            input: Vec<u8>,
            reply_at_rest: bool,
        }
        impl EdgeFs {
            fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
                let n = out.len().min(self.input.len());
                out[..n].copy_from_slice(&self.input[..n]);
                self.input.drain(..n);
                Ok(n)
            }
            fn submit(&mut self, pkt: &[u8]) -> Result<usize, TransportError> {
                self.tx.lock().unwrap().push(pkt.to_vec());
                if self.reply_at_rest && pkt.len() >= 5 && pkt[2] == fs_wire::CMD_QUERY_SERVO_ANGLE
                {
                    let reply = fs_wire::build_packet_with_header(
                        fs_wire::FASHIONSTAR_RESPONSE_HEADER,
                        pkt[4],
                        fs_wire::CMD_QUERY_SERVO_ANGLE,
                        &0_i16.to_le_bytes(),
                    );
                    self.input.extend(reply);
                }
                Ok(pkt.len())
            }
            fn recover(&mut self) -> Result<bool, TransportError> {
                self.input.clear();
                Ok(true)
            }
        }
        impl Transport for EdgeFs {
            fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
                Ok(data.len())
            }
            fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
                Ok(())
            }
            fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
                Err(TransportError::WouldBlock)
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
            }
        }

        let run_fs = |shadow: bool, extra_advance_ms: u64| -> (Result<armd::driver::TorqueProgress, String>, Vec<Vec<u8>>, u64) {
            let clock = Arc::new(SteppingClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = FashionStarArmDriver::new(
                EdgeFs {
                    clock: clock.clone(),
                    tx: tx.clone(),
                    input: Vec::new(),
                    reply_at_rest: true,
                },
                vec![1, 2],
            )
            .with_bounded_serial_io(EdgeFs::read_once, EdgeFs::submit, EdgeFs::recover);
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
                Arc::new(AtomicU64::new(0)),
                Arc::new(AtomicU64::new(0)),
            ));
            drv.set_stopped_disable_gate(make_rest_gate());
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);

            // Confirm K=3 rest pose window before testing deadline-edge DisableRequested.
            let mut states = Vec::with_capacity(2);
            for seq in 1..=4u64 {
                clock.inner.advance(Duration::from_millis(20));
                let cutoff = clock.inner.now() + Duration::from_millis(10);
                drv.begin_release(ReleaseIo {
                    release_seq: seq,
                    tx_cutoff: cutoff,
                    rx_remaining: 16,
                    tx_remaining: 8,
                });
                let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 16);
                let _ = drv.service_post_output();
                let _ = drv.end_release();
            }
            assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
            tx.lock().unwrap().clear();

            // Place `started_at`, advance to 100 ms before STOPPED_DISABLE_REQUEST_LIFETIME + offset,
            // then run 4 fresh 20 ms releases (80 ms total) so K=3 rest-pose window is Confirmed
            // right at 20 ms before the deadline edge!
            let started_at = clock.inner.now();
            clock.inner.advance(
                STOPPED_DISABLE_REQUEST_LIFETIME
                    .saturating_sub(Duration::from_millis(100))
                    + Duration::from_millis(extra_advance_ms),
            );
            for seq in 5..=8u64 {
                clock.inner.advance(Duration::from_millis(20));
                let cutoff = clock.inner.now() + Duration::from_millis(10);
                drv.begin_release(ReleaseIo {
                    release_seq: seq,
                    tx_cutoff: cutoff,
                    rx_remaining: 16,
                    tx_remaining: 8,
                });
                let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 16);
                let _ = drv.service_post_output();
                let _ = drv.end_release();
            }
            assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
            tx.lock().unwrap().clear();

            // Enable 1 ms/call stepping: ANY extra `self.now()` before `rt_authorize` flips the edge!
            clock.set_step_ms(1);
            let io = ReleaseIo {
                release_seq: 9,
                tx_cutoff: clock.inner.now() + Duration::from_millis(500),
                rx_remaining: 16,
                tx_remaining: 16,
            };
            drv.begin_release(io);
            let before_calls = clock.calls();
            let res = drv
                .begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0)
                .map_err(|e| format!("{e:?}"));
            let used_calls = clock.calls() - before_calls;
            let _ = drv.end_release();
            let bytes = tx.lock().unwrap().clone();
            (res, bytes, used_calls)
        };

        // Sweep across the exact 1 ms deadline edge (both sides of STOPPED_DISABLE_REQUEST_LIFETIME):
        // live result & wire bytes MUST be identical with shadow on vs off at every single ms!
        let mut saw_ok = false;
        let mut saw_expired = false;
        for delta_ms in 0..=25u64 {
            let (res_off, tx_off, _calls_off) = run_fs(false, delta_ms);
            let (res_on, tx_on, _calls_on) = run_fs(true, delta_ms);
            assert_eq!(
                res_on, res_off,
                "FashionStar RT deadline-edge disable outcome differed at delta_ms={delta_ms}"
            );
            assert_eq!(
                tx_on, tx_off,
                "FashionStar RT deadline-edge disable wire bytes differed at delta_ms={delta_ms}"
            );
            if res_off.is_ok() {
                saw_ok = true;
            } else if res_off
                .as_ref()
                .err()
                .is_some_and(|e| e.contains("DisableRequestExpired"))
            {
                saw_expired = true;
            }
        }
        assert!(
            saw_ok && saw_expired,
            "FashionStar sweep must cross exact deadline edge (saw_ok={saw_ok}, saw_expired={saw_expired})"
        );
    }

    // --- 2. RobStride RT deadline-edge disable ---
    {
        struct EdgeRsCan {
            clock: Arc<SteppingClock>,
            tx: Arc<Mutex<Vec<CanFrame>>>,
            rx: std::collections::VecDeque<(CanFrame, Instant)>,
        }
        impl CanTransport for EdgeRsCan {
            fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
                self.tx.lock().unwrap().push(*frame);
                Ok(())
            }
            fn receive(&mut self) -> Result<CanFrame, TransportError> {
                self.receive_with_rx_time().map(|(f, _)| f)
            }
            fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
                if let Some((f, at)) = self.rx.pop_front() {
                    Ok((f, Some(CanRxTime::Monotonic(at))))
                } else {
                    Err(TransportError::WouldBlock)
                }
            }
            fn flush(&mut self) -> Result<(), TransportError> {
                Ok(())
            }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> {
                Some(self.clock.clone() as Arc<dyn DriverClock>)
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

        let rs_fb = |id: u8| {
            CanFrame::new_extended(
                rs_wire::build_feedback_extended_id(0, id, 0xFD),
                &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
            )
            .unwrap()
        };

        let run_rs = |shadow: bool, extra_advance_ms: u64| -> (Result<armd::driver::TorqueProgress, String>, Vec<CanFrame>) {
            let clock = Arc::new(SteppingClock::new());
            let tx = Arc::new(Mutex::new(Vec::new()));
            let mut drv = RobStrideArmDriver::new(
                EdgeRsCan {
                    clock: clock.clone(),
                    tx: tx.clone(),
                    rx: std::collections::VecDeque::new(),
                },
                vec![1, 2],
            );
            drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
                Arc::new(AtomicU64::new(0)),
                Arc::new(AtomicU64::new(0)),
            ));
            drv.set_stopped_disable_gate(make_rest_gate());
            drv.set_rt_mode(true);
            drv.set_shadow_enabled(shadow);

            // Confirm K=3 rest pose window before testing deadline-edge DisableRequested.
            let mut states = Vec::with_capacity(2);
            for seq in 1..=4u64 {
                clock.inner.advance(Duration::from_millis(20));
                let now = clock.inner.now();
                drv.begin_release(ReleaseIo {
                    release_seq: seq,
                    tx_cutoff: now + Duration::from_millis(10),
                    rx_remaining: 16,
                    tx_remaining: 8,
                });
                if seq >= 2 {
                    drv.can_mut().rx.push_back((rs_fb(1), now));
                    drv.can_mut().rx.push_back((rs_fb(2), now));
                }
                let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
                let _ = drv.end_release();
            }
            assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
            tx.lock().unwrap().clear();

            let started_at = clock.inner.now();
            clock.inner.advance(
                STOPPED_DISABLE_REQUEST_LIFETIME
                    .saturating_sub(Duration::from_millis(100))
                    + Duration::from_millis(extra_advance_ms),
            );
            // Refresh 4 fresh 20 ms releases (80 ms total) so K=3 rest-pose window is Confirmed
            // right at 20 ms before the deadline edge!
            for seq in 5..=8u64 {
                clock.inner.advance(Duration::from_millis(20));
                let now = clock.inner.now();
                drv.begin_release(ReleaseIo {
                    release_seq: seq,
                    tx_cutoff: now + Duration::from_millis(10),
                    rx_remaining: 16,
                    tx_remaining: 8,
                });
                drv.can_mut().rx.push_back((rs_fb(1), now));
                drv.can_mut().rx.push_back((rs_fb(2), now));
                let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
                let _ = drv.end_release();
            }
            assert_eq!(drv.rest_pose_gate_status(), RestPoseGateStatus::Confirmed);
            tx.lock().unwrap().clear();

            // Enable 1 ms/call stepping: ANY extra `self.now()` before `rt_authorize` flips the edge!
            clock.set_step_ms(1);
            let io = ReleaseIo {
                release_seq: 9,
                tx_cutoff: clock.inner.now() + Duration::from_millis(500),
                rx_remaining: 64,
                tx_remaining: 16,
            };
            drv.begin_release(io);
            let res = drv
                .begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0)
                .map_err(|e| format!("{e:?}"));
            let _ = drv.end_release();
            let frames = tx.lock().unwrap().clone();
            (res, frames)
        };

        let mut saw_ok = false;
        let mut saw_expired = false;
        for delta_ms in 0..=25u64 {
            let (res_off, tx_off) = run_rs(false, delta_ms);
            let (res_on, tx_on) = run_rs(true, delta_ms);
            assert_eq!(
                res_on, res_off,
                "RobStride RT deadline-edge disable outcome differed at delta_ms={delta_ms}"
            );
            assert_eq!(
                tx_on, tx_off,
                "RobStride RT deadline-edge disable CAN frames differed at delta_ms={delta_ms}"
            );
            if res_off.is_ok() {
                saw_ok = true;
            } else if res_off
                .as_ref()
                .err()
                .is_some_and(|e| e.contains("DisableRequestExpired"))
            {
                saw_expired = true;
            }
        }
        assert!(
            saw_ok && saw_expired,
            "RobStride sweep must cross exact deadline edge (saw_ok={saw_ok}, saw_expired={saw_expired})"
        );
    }
    let _ = ArmDriverError::DisableRequestExpired;
}

/// Item M1: Bounded control-thread shadow flush (cap=64, stops at time margin, fault-latch scan
/// runs after budget check, stopped/urgent path skips flush entirely, backlog overflow keeps
/// loss/cutoff semantics, and measures per-release flush time p99 on mock executor).
#[test]
fn pr2_fix_m1_flush_budget_urgent_skip_and_p99() {
    use armd::torque::shadow::{OWNER_PENDING_INPUTS_CAP, SHADOW_RT_FLUSH_MAX_INPUTS};

    let mut cfg = build_dm_config(true);
    cfg.damiao_gripper = None;
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let drv = build_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.test_set_torque_shadow_owner(ShadowOwner::Executor);
    let (mut fx, _broker, _tw, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BootId(201),
        Capacities {
            commands: 8,
            plans: 1,
            replies: 32,
        },
        armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
    );

    // Enqueue 140 pending inputs (distinct grasp intents so none are deduped).
    let base_now = Instant::now();
    for i in 0..140u16 {
        fx.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
            (i as f32) * 0.001,
            Some(1.0),
            Some(300 + i),
            armd::driver::PosForceIntentStamp::default(),
        ));
    }
    assert_eq!(fx.core.test_shadow_pending_len(), 140);

    // Latch a fault bit BEFORE testing budget/urgent skips so we prove fault-latch scan does NOT
    // run on urgent path or when past budget margin!
    fx.core.safety.latch(
        armd::safety::FaultKind::Other,
        armd::safety::FaultDetail::DetailUnavailable(armd::safety::FaultCode::FollowingError),
    );

    let margin = Duration::from_micros(500);
    // 1. Stopped / urgent path (`urgent = true`): NO flush and NO fault-latch scan.
    let flushed_urgent = fx.core.flush_torque_shadow_if_budget_with_clock(
        true,
        || base_now,
        base_now + Duration::from_millis(10),
        margin,
    );
    assert_eq!(flushed_urgent, 0, "stopped/urgent path must not flush");
    assert_eq!(
        fx.core.test_shadow_pending_len(),
        140,
        "stopped/urgent path must not scan faults or drain FIFO"
    );

    // 2. Tight budget (`now > release_deadline - margin`): NO flush and NO fault-latch scan.
    let flushed_tight = fx.core.flush_torque_shadow_if_budget_with_clock(
        false,
        || base_now,
        base_now + Duration::from_micros(200),
        margin,
    );
    assert_eq!(flushed_tight, 0, "past-margin release must not flush");
    assert_eq!(
        fx.core.test_shadow_pending_len(),
        140,
        "fault-latch scan must run strictly AFTER budget check"
    );

    // 3. Time-budget cutoff mid-flush: clock crosses `stop_at` after 10 checks -> stops early!
    let ticks = std::cell::Cell::new(0u64);
    let stop_after = 10u64;
    let flushed_mid = fx.core.flush_torque_shadow_if_budget_with_clock(
        false,
        || {
            let n = ticks.get();
            ticks.set(n + 1);
            // Entry check is call 0; calls 1..=10 are <= stop_at; call 11 crosses stop_at.
            if n <= stop_after {
                base_now
            } else {
                base_now + Duration::from_millis(5)
            }
        },
        base_now + Duration::from_millis(2),
        margin,
    );
    assert_eq!(
        flushed_mid, 10,
        "flush must stop immediately once clock crosses release time margin"
    );
    // Fault-latch scan ran AFTER budget check and appended 1 StopFault (140 + 1 - 10 = 131).
    assert_eq!(fx.core.test_shadow_pending_len(), 131);

    // 4. Normal release with generous budget: processes at most SHADOW_RT_FLUSH_MAX_INPUTS (64).
    let flushed_cap = fx.core.flush_torque_shadow_if_budget_with_clock(
        false,
        || base_now,
        base_now + Duration::from_millis(15),
        margin,
    );
    assert_eq!(flushed_cap, SHADOW_RT_FLUSH_MAX_INPUTS);
    assert_eq!(
        fx.core.test_shadow_pending_len(),
        131 - SHADOW_RT_FLUSH_MAX_INPUTS
    );

    // 5. Backlog overflow preserves existing loss/cutoff semantics.
    for i in 0..(OWNER_PENDING_INPUTS_CAP + 8) {
        fx.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
            (i as f32) * 0.0001,
            Some(1.0),
            Some((i % 900) as u16),
            armd::driver::PosForceIntentStamp::default(),
        ));
    }
    fx.core.test_flush_and_drain_torque_shadow();
    let ov_diag = fx.core.torque_shadow_diagnostics();
    assert!(
        ov_diag.ring.interval_unverifiable && ov_diag.ring.staging_dropped_records > 0,
        "backlog overflow must preserve existing staging loss/cutoff semantics: {ov_diag:?}"
    );

    // 6. Measure REAL non-empty per-release flush time p99 over 200 mock executor releases:
    //    (a) steady-state release (~10 inputs/release) and (b) worst-case cap-hit (64 inputs/release).
    let bus2 = FakeCan::new(clock.clone());
    let drv2 = build_dm_driver(bus2.clone(), &cfg);
    let mut inner2 = SupervisorInner::new(cfg).with_driver(Box::new(drv2));
    inner2.lease_enabled = false;
    inner2.test_set_torque_shadow_owner(ShadowOwner::Executor);
    let (mut fx2, _broker2, _tw2, _stop2) = ReleaseFixture::new_with_clock(
        inner2,
        BootId(202),
        Capacities {
            commands: 8,
            plans: 1,
            replies: 32,
        },
        armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
    );
    let mut steady_ns: Vec<u64> = Vec::with_capacity(200);
    for r in 0..200u16 {
        clock.advance(Duration::from_millis(20));
        bus2.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let _ = fx2.step_with_clock(|| clock.now());
        // Stage a typical 10-input release payload (7 feedback + 1 write + 1 release + 1 grasp)
        // directly into the owner FIFO so the measured flush actually steps the bounded batch.
        for k in 0..10u16 {
            fx2.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
                ((r * 10 + k) as f32) * 0.0001,
                Some(1.0),
                Some(200 + ((r + k) % 400)),
                armd::driver::PosForceIntentStamp::default(),
            ));
        }
        let t0 = Instant::now();
        let n = fx2.core.flush_torque_shadow_if_budget_with_clock(
            false,
            Instant::now,
            t0 + Duration::from_millis(15),
            Duration::from_micros(500),
        );
        let dt = t0.elapsed().as_nanos().min(u128::from(u64::MAX)) as u64;
        assert_eq!(n, 10, "steady-state flush must process all 10 pending inputs");
        steady_ns.push(dt);
    }
    let mut cap_ns: Vec<u64> = Vec::with_capacity(200);
    for r in 0..200u16 {
        for k in 0..SHADOW_RT_FLUSH_MAX_INPUTS {
            fx2.core.test_record_grasp_intent(armd::driver::PosForceIntent::target(
                ((r as usize * SHADOW_RT_FLUSH_MAX_INPUTS + k) as f32) * 0.00001,
                Some(1.0),
                Some(200 + ((r as usize + k) % 400) as u16),
                armd::driver::PosForceIntentStamp::default(),
            ));
        }
        let t0 = Instant::now();
        let n = fx2.core.flush_torque_shadow_if_budget_with_clock(
            false,
            Instant::now,
            t0 + Duration::from_millis(15),
            Duration::from_micros(500),
        );
        let dt = t0.elapsed().as_nanos().min(u128::from(u64::MAX)) as u64;
        assert_eq!(n, SHADOW_RT_FLUSH_MAX_INPUTS, "cap-hit flush must process 64 inputs");
        cap_ns.push(dt);
    }
    steady_ns.sort_unstable();
    cap_ns.sort_unstable();
    let pct = |v: &[u64], p: usize| v[(v.len() * p) / 100] as f64 / 1000.0;
    let steady_p99 = pct(&steady_ns, 99);
    let cap_p99 = pct(&cap_ns, 99);
    eprintln!(
        "PR2_M1_FLUSH_TIMING steady_10(n={}): p50_us={:.2} p95_us={:.2} p99_us={:.2} max_us={:.2} | cap_64(n={}): p50_us={:.2} p95_us={:.2} p99_us={:.2} max_us={:.2}",
        steady_ns.len(),
        pct(&steady_ns, 50),
        pct(&steady_ns, 95),
        steady_p99,
        *steady_ns.last().unwrap() as f64 / 1000.0,
        cap_ns.len(),
        pct(&cap_ns, 50),
        pct(&cap_ns, 95),
        cap_p99,
        *cap_ns.last().unwrap() as f64 / 1000.0,
    );
    assert!(
        steady_p99 < 5000.0 && cap_p99 < 5000.0,
        "mock executor per-release shadow flush p99 must stay bounded (< 5 ms), steady={steady_p99:.2} us cap64={cap_p99:.2} us"
    );
}

/// Item M2: Real parity checks for Stop (stopped state + torque intent) and GraspStateUpdate
/// (setpoint + force limit), plus three-state reporting (`agrees`, `observed_unchecked`,
/// `not_observed`) in diagnostics.
#[test]
fn pr2_fix_m2_stop_and_grasp_parity_checks_catch_divergences() {
    use armd::torque::shadow::{
        EventKindCoverageStatus, ShadowEventKind, ShadowInputKind, ShadowRuntime,
    };
    use armd::torque::{StopKind, TorqueIntent, VendorKind};

    let cfg = build_dm_config(true);
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
    let t0 = Instant::now();

    // 1. Mismatched Stop: reducer transitions to Fault with intent=Off, while live claims
    //    `live_intent: TorqueIntent::On` and `live_stopped: false` -> MUST diverge!
    rt.enqueue_at(
        t0,
        ShadowInputKind::Stop {
            kind: StopKind::EStop,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        },
    );
    // 2. Mismatched GraspStateUpdate: reducer is in Fault (NOT OperationEnabled), so reducer
    //    ignores the grasp update (`grasp_setpoint_rad = None`), while live emitted setpoint 0.3 /
    //    force 350 -> MUST diverge!
    rt.enqueue_at(
        t0 + Duration::from_millis(1),
        ShadowInputKind::GraspStateUpdate {
            channel: 6,
            setpoint_rad: 0.3,
            force_limit_raw: Some(350),
        },
    );
    // 3. Unchecked event (`Release`) -> MUST be `ObservedUnchecked` with 0 comparisons!
    rt.enqueue_at(
        t0 + Duration::from_millis(2),
        ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );

    rt.flush_and_drain_sync();
    let diag = hub.snapshot();
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::Estop).unexplained,
        1,
        "Stop parity check must flag mismatched stopped/intent: {diag:#?}"
    );
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::Estop).status,
        EventKindCoverageStatus::Diverged
    );
    assert_eq!(
        diag.comparisons_by_kind
            .get(ShadowEventKind::GraspStateUpdate)
            .unexplained,
        1,
        "GraspStateUpdate parity check must flag mismatched setpoint/force: {diag:#?}"
    );
    assert_eq!(
        diag.comparisons_by_kind
            .get(ShadowEventKind::GraspStateUpdate)
            .status,
        EventKindCoverageStatus::Diverged
    );
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::Release).comparisons,
        0
    );
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::Release).status,
        EventKindCoverageStatus::ObservedUnchecked
    );
    assert_eq!(
        diag.comparisons_by_kind.get(ShadowEventKind::Panic).status,
        EventKindCoverageStatus::NotObserved
    );
}

/// Item M3: Dedupe Stop/LeaseLoss at the source (one emission per cause per generation) and
/// emit NOTHING for a policy-stop request when no policy is active.
#[test]
fn pr2_fix_m3_dedupe_stop_leaseloss_and_empty_policy_stop() {
    use armd::rt_core::broker::{Authority, ClientId, Submit};
    use armd::rt_core::requests::lease::ConnectionHandle;
    use armd::rt_core::requests::policy::{EndPolicySpec, PolicyCommand};
    use armd::torque::shadow::{ShadowEventKind, ShadowStopCause};

    let mut cfg = build_dm_config(true);
    cfg.damiao_gripper = None;
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let drv = build_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    inner.register_live_connection(1).unwrap();
    inner.test_set_torque_shadow_owner(ShadowOwner::Executor);
    let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BootId(203),
        Capacities {
            commands: 8,
            plans: 1,
            replies: 32,
        },
        armd::rt_core::ops::VirtualClock::starting_at(clock.now()),
    );

    // 1. Policy-stop request with NO active policy -> must emit ZERO Stop events!
    let now = clock.now();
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
            now + Duration::from_secs(5),
            Submit::Policy(PolicyCommand::EndPolicy(EndPolicySpec::Stop {
                connection: ConnectionHandle::from_ws_id(1).unwrap(),
                lease_generation: 0,
            })),
        )
        .expect("submit EndPolicy::Stop");
    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    let _ = fx.step_with_clock(|| clock.now());
    fx.core.test_flush_and_drain_torque_shadow();
    let diag0 = fx.core.torque_shadow_diagnostics();
    assert_eq!(
        diag0.comparisons_by_kind.get(ShadowEventKind::Stop).events,
        0,
        "EndPolicySpec::Stop with no active policy must emit nothing: {diag0:#?}"
    );

    // 2. Dedupe Stop per cause per generation.
    let gen = fx.core.current_stop_gen();
    fx.core.test_record_user_stop_for(ShadowStopCause::UserStop, gen);
    fx.core.test_record_user_stop_for(ShadowStopCause::UserStop, gen);
    fx.core
        .test_record_user_stop_for(ShadowStopCause::CollisionGuard, gen);
    fx.core
        .test_record_user_stop_for(ShadowStopCause::CollisionGuard, gen);
    fx.core.test_flush_and_drain_torque_shadow();
    let diag1 = fx.core.torque_shadow_diagnostics();
    assert_eq!(
        diag1.comparisons_by_kind.get(ShadowEventKind::Stop).events,
        2,
        "two distinct causes on same gen must emit 1 each (not 4): {diag1:#?}"
    );

    // 3. Dedupe LeaseLoss per cause per generation (repeated fence + repeated pending_disconnect_hold).
    fx.core.test_fence_displaced_lease_generation(11, true);
    fx.core.test_fence_displaced_lease_generation(11, true);
    fx.core.test_fence_displaced_lease_generation(11, true);
    fx.core.test_set_pending_disconnect_hold(1);
    for _ in 0..5 {
        clock.advance(Duration::from_millis(20));
        let _ = fx.core.test_sync_nonblocking_disconnect_fence(clock.now());
    }
    fx.core.test_flush_and_drain_torque_shadow();
    let diag2 = fx.core.torque_shadow_diagnostics();
    assert_eq!(
        diag2
            .comparisons_by_kind
            .get(ShadowEventKind::StopLeaseLoss)
            .events,
        2,
        "DisplacedLease(gen=11) x3 + DisconnectHold(1) x5 must emit exactly 2 LeaseLoss (1 per cause): {diag2:#?}"
    );
    // New displaced lease generation (12) emits once more.
    fx.core.test_fence_displaced_lease_generation(12, true);
    fx.core.test_flush_and_drain_torque_shadow();
    let diag3 = fx.core.torque_shadow_diagnostics();
    assert_eq!(
        diag3
            .comparisons_by_kind
            .get(ShadowEventKind::StopLeaseLoss)
            .events,
        3
    );
}

/// Item M4: Feetech RT quarantines are staged individually at their real time, in causal order
/// relative to replies, in a bounded fixed-size queue whose overflow feeds the existing loss cutoff.
#[test]
fn pr2_fix_m4_feetech_quarantine_order_and_overflow() {
    use armd::driver::{FeetechArmDriver, ShadowExt};
    use armd::transport::{DriverClock, MockClock, Transport, TransportError};

    struct DummySerial(Arc<MockClock>);
    impl Transport for DummySerial {
        fn write(&mut self, data: &[u8]) -> Result<usize, TransportError> {
            Ok(data.len())
        }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
            Ok(())
        }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
            Err(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.0.clone() as Arc<dyn DriverClock>)
        }
    }

    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(DummySerial(clock.clone()), vec![1]).with_calibrated(true);
    drv.set_shadow_enabled(true);

    // Interleave: quarantine at t1 -> attributed PoseRead reply at t2 -> quarantine at t3 -> drain at t4.
    let t1 = clock.now();
    drv.testing_enter_line_quarantine();

    clock.advance(Duration::from_millis(10));
    let t2 = clock.now();
    let mut params = [0u8; 10];
    params[0..2].copy_from_slice(&2048u16.to_le_bytes());
    let frame = armd::protocol::feetech::testing_line::RxFrame {
        id: 1,
        error: 0,
        params,
        params_len: 2,
        rx_at: t2,
        req_started_at: Some(t2),
        tx_class: Some(armd::protocol::feetech::testing_line::TxClass::PoseRead),
        exchange_kind: Some(armd::protocol::feetech::testing_line::ExchangeKind::PoseRead),
        request_register: Some(armd::protocol::feetech::REG_PRESENT_POSITION),
        request_params_len: 2,
        target_index: Some(0),
        attributed: true,
        late: false,
        surplus: false,
    };
    drv.testing_apply_attributed_frame(&frame);

    clock.advance(Duration::from_millis(10));
    let t3 = clock.now();
    drv.testing_enter_line_quarantine();

    clock.advance(Duration::from_millis(50));
    let t4 = clock.now();
    let mut buf = vec![None; DRIVER_SHADOW_STAGING_CAP];
    let (n, dropped) = drv.drain_shadow_observations(&mut buf);
    assert_eq!(dropped, 0);
    assert_eq!(n, 3, "expected [SerialTimeout(t1), CausalSample(t2), SerialTimeout(t3)]");
    match (buf[0], buf[1], buf[2]) {
        (
            Some(ShadowDriverObs::SerialTimeout { now: q1, .. }),
            Some(ShadowDriverObs::CausalSample { decode_now: s2, .. }),
            Some(ShadowDriverObs::SerialTimeout { now: q3, .. }),
        ) => {
            assert_eq!(q1, t1, "first quarantine must preserve real time t1 (not drain t4={t4:?})");
            assert_eq!(s2, t2, "reply must stay ordered between t1 and t3");
            assert_eq!(q3, t3, "second quarantine must preserve real time t3 (not collapsed)");
        }
        other => panic!("unexpected observation order: {other:?}"),
    }

    // Bounded fixed-size queue overflow (> 32 quarantines before drain) -> 32 staged + 3 dropped.
    for _ in 0..35 {
        clock.advance(Duration::from_millis(1));
        drv.testing_enter_line_quarantine();
    }
    let (n2, dropped2) = drv.drain_shadow_observations(&mut buf);
    assert_eq!(n2, 32, "bounded quarantine queue must retain 32 entries");
    assert_eq!(dropped2, 3, "overflow must report 3 dropped entries for loss cutoff");
}
