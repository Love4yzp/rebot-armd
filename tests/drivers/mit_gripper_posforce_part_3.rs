
#[test]
fn pos_force_full_stroke_close_plans_at_close_speed_without_timeout() {
    use std::sync::Arc;
    use armd::motion::{GripperCommand, GripperRequest};
    use armd::supervisor::SupervisorInner;
    use armd::transport::{CanTransport, DriverClock, TransportError};

    const DT: f64 = 0.02;

    /// Wraps `FakeBus` so J7 moves at the wire-encoded speed limit (`vel_raw * 0.01` rad/s in
    /// pos-force 0x307; `vlim` in POS_VEL 0x107) instead of teleporting instantaneously.
    #[derive(Clone)]
    struct RateLimitedBus {
        inner: FakeBus,
        dt: f32,
    }

    impl CanTransport for RateLimitedBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let prev_q = self.inner.with(|s| s.motors[J7].q);
            self.inner.transmit(frame)?;
            if frame.id == 0x307 || frame.id == 0x107 {
                self.inner.with(|s| {
                    let m = &mut s.motors[J7];
                    if !m.enabled { return; }
                    let target_p = f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]]);
                    let wire_v = if frame.id == 0x307 {
                        f32::from(u16::from_le_bytes([frame.data[4], frame.data[5]])) * 0.01
                    } else {
                        f32::from_le_bytes([frame.data[4], frame.data[5], frame.data[6], frame.data[7]]).abs()
                    };
                    let max_step = wire_v * self.dt;
                    let delta = (target_p - prev_q).clamp(-max_step, max_step);
                    let mut next_q = prev_q + delta;
                    if let Some(stop) = m.stop_at {
                        if next_q > stop {
                            next_q = stop;
                            m.tau = f32::from(u16::from_le_bytes([frame.data[6], frame.data[7]])) * 0.002;
                        }
                    }
                    m.q = next_q;
                    m.v = (next_q - prev_q) / self.dt;
                    // Replace the feedback frame pushed by FakeBus with the rate-limited state.
                    let updated = m.feedback_frame();
                    if let Some(last) = s.pending.back_mut().filter(|f| f.id == updated.id) {
                        *last = updated;
                    } else if let Some(last) = s.rx.back_mut().filter(|f| f.id == updated.id) {
                        *last = updated;
                    }
                });
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> { self.inner.receive_timestamped() }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
    }

    let make_sup = |pos_force_speed: Option<f32>, start_j7: f32| {
        let clock = MockClock::new();
        let inner_bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        inner_bus.with(|s| {
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() { m.q = 0.0; if i == J7 { m.q = start_j7; } }
        });
        let bus = RateLimitedBus { inner: inner_bus.clone(), dt: DT as f32 };
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap();
        let mut cfg = ArmConfig::rebot_dm();
        if let Some(close_speed) = pos_force_speed {
            d = d.with_gripper_pos_force(GripperPosForce { close_speed_rad_s: close_speed, ..pf() }).unwrap();
            cfg.damiao_gripper = Some(DamiaoGripperDrive { close_speed_rad_s: close_speed, ..DamiaoGripperDrive::rebot_dm() });
        } else {
            d = d.with_gripper_pos_vel(J7);
            cfg.damiao_gripper = Some(DamiaoGripperDrive::legacy_pos_vel());
        }
        d.read_joint_states().unwrap();
        inner_bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        let mut sup = Box::new(SupervisorInner::new(cfg).with_driver(Box::new(d)));
        sup.lease_enabled = false;
        sup.tick(DT);
        { let __s = sup.current_admission_stamp(); sup.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        sup.tick(DT);
        (sup, inner_bus, clock)
    };

    let run_to_end = |sup: &mut SupervisorInner, clock: &MockClock, id: u64, max_s: f64| {
        for _ in 0..(max_s / DT) as usize {
            clock.advance(Duration::from_millis(20));
            sup.tick(DT);
            let a = sup.last_action.clone().unwrap();
            assert_eq!(a.id, id);
            if !a.is_running() { return a; }
        }
        panic!("action {id} still running after {max_s} s: {:?}", sup.last_action);
    };

    // 1. Pos-force full-stroke close (-5.7 -> 0.0) via Move(0.0) and Close(grasp=false):
    //    expected duration >= 5.7 / 0.30 s, completes without GRIPPER_TIMEOUT, all close frames <= 0.30 rad/s.
    for req in [
        GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: None, tag: None },
        GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: 1.0, timeout_s: None, tag: None },
    ] {
        let (mut sup, inner_bus, clock) = make_sup(Some(0.30), -5.7);
        inner_bus.clear_log();
        let epoch = sup.safety.epoch_id();
        let (id, expected) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a, req.clone(), epoch)) } }.unwrap();
        assert!(expected >= 5.7 / 0.30, "req={req:?}: expected_duration {expected:.2} s < {:.2} s", 5.7 / 0.30);
        let a = run_to_end(&mut sup, &clock, id, 25.0);
        assert_eq!(a.state, "done", "req={req:?}: {a:?}");
        assert!(sup.measured_positions[J7].abs() < 0.05, "req={req:?}: J7 ended at {}", sup.measured_positions[J7]);
        let close_frames = j7_commands(&inner_bus.tx_log());
        assert!(!close_frames.is_empty());
        let close_raw = damiao::pos_force_vel_raw(0.30);
        assert!(close_frames.iter().all(|f| {
            let r = u16::from_le_bytes([f.data[4], f.data[5]]);
            f.id == 0x307 && (1..=close_raw).contains(&r)
        }), "closing frame out of 1..={close_raw} vel_raw range");
    }

    // 2. Pos-force opening (0.0 -> -5.7) keeps the requested 1.0 rad/s speed limit (not slowed to 0.30).
    let (mut sup, inner_open, clock) = make_sup(Some(0.30), 0.0);
    inner_open.clear_log();
    let epoch = sup.safety.epoch_id();
    let open_req = GripperRequest { command: GripperCommand::Open, fraction: None, grasp: false, speed: 1.0, timeout_s: None, tag: None };
    let (id, expected_open) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a, open_req, epoch)) } }.unwrap();
    assert!(expected_open > 5.7 && expected_open < 8.0, "opening slowed unexpectedly: {expected_open:.2} s");
    let a = run_to_end(&mut sup, &clock, id, 10.0);
    assert_eq!(a.state, "done", "{a:?}");
    assert!((sup.measured_positions[J7] - (-5.7)).abs() < 0.05, "J7 open {}", sup.measured_positions[J7]);
    assert!(j7_commands(&inner_open.tx_log()).iter().all(|f| f.id == 0x307 && u16::from_le_bytes([f.data[4], f.data[5]]) >= 1),
        "opening emitted zero vel_raw frame");

    // 3. Legacy pos_vel mode full-stroke close (-5.7 -> 0.0) is unchanged (1.0 rad/s, expected < 8.0 s).
    let (mut sup, _inner_bus, clock) = make_sup(None, -5.7);
    let epoch = sup.safety.epoch_id();
    let close_req = GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: None, tag: None };
    let (id, expected_pv) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a, close_req, epoch)) } }.unwrap();
    assert!(expected_pv > 5.7 && expected_pv < 8.0, "pos_vel expected_duration changed: {expected_pv:.2} s");
    let a = run_to_end(&mut sup, &clock, id, 10.0);
    assert_eq!(a.state, "done", "{a:?}");
    assert!(sup.measured_positions[J7].abs() < 0.05, "pos_vel J7 {}", sup.measured_positions[J7]);

    // 4. Quantization boundary (0.03_f32 floors to raw 2 = 0.02 rad/s on the wire):
    //    planner uses the quantized 0.02 rad/s rate (not unquantized 0.03), does not double-floor
    //    wire velocity to raw 1 (0.01 rad/s), and never emits vel_raw == 0 (even during braking).
    assert_eq!(damiao::pos_force_vel_raw(0.03), 2);
    let (mut sup_full, _, _) = make_sup(Some(0.03), -5.7);
    let ep_full = sup_full.safety.epoch_id();
    let (_, expected_full_q) = { let s = sup_full.current_admission_stamp(); { let __s = s; sup_full.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
        GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: None, tag: None },
        ep_full,
    )) } }.unwrap();
    assert!(expected_full_q >= 5.7 / 0.02, "expected quantized duration >= 285 s, got {expected_full_q:.2} s");

    // 0.20 rad at 0.02 rad/s takes ~10.25 s: fails under unquantized 0.03 timeout (~9.4 s) AND
    // fails if double-floored to raw 1 (20 s vs 12.75 s timeout).
    let (mut sup_q, inner_q, clock_q) = make_sup(Some(0.03), -0.20);
    inner_q.clear_log();
    let ep_q = sup_q.safety.epoch_id();
    let (id_q, expected_q) = { let s = sup_q.current_admission_stamp(); { let __s = s; sup_q.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
        GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: None, tag: None },
        ep_q,
    )) } }.unwrap();
    assert!(expected_q >= 0.20 / 0.02, "quantized expected_duration {expected_q:.2} s < 10.0 s");
    let aq = run_to_end(&mut sup_q, &clock_q, id_q, 15.0);
    assert_eq!(aq.state, "done", "quantized 0.03->0.02 close failed: {aq:?}");
    assert!(sup_q.measured_positions[J7].abs() < 0.05, "quantized J7 {}", sup_q.measured_positions[J7]);
    let q_vel_raws: Vec<u16> = j7_commands(&inner_q.tx_log()).iter()
        .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
        .collect();
    assert!(!q_vel_raws.is_empty());
    assert!(q_vel_raws.iter().all(|&r| (1..=2).contains(&r)), "wire speed out of 1..=2: {q_vel_raws:?}");
    assert!(q_vel_raws.contains(&2), "wire speed double-floored below raw 2: {q_vel_raws:?}");

    // 5. Zero-encoding speeds (< 0.01 rad/s wire quantization, including 0.01_f32 which rounds
    //    below 0.01 in IEEE-754) are rejected across config validation, driver builder, per-action
    //    admission (without mutating supervisor state), and direct final-writer batches (0 frames sent).
    for bad_speed in [0.005_f32, 0.01_f32] {
        assert_eq!(damiao::pos_force_vel_raw(bad_speed), 0);
        let mut bad_cfg = ArmConfig {
            damiao_gripper: Some(DamiaoGripperDrive { close_speed_rad_s: bad_speed, ..DamiaoGripperDrive::rebot_dm() }),
            ..ArmConfig::rebot_dm()
        };
        assert!(bad_cfg.validate().is_err(), "PosForce config accepted zero-encoding close_speed {bad_speed}");
        let bus = FakeBus::new(&b601_limits());
        assert!(
            DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
                .with_gripper_pos_force(GripperPosForce { close_speed_rad_s: bad_speed, ..pf() })
                .is_err(),
            "driver accepted zero-encoding close_speed {bad_speed}"
        );

        // Per-action admission rejects both closing and opening zero-encoding speeds without
        // committing action state or mutating releasing / target_positions.
        for cmd in [GripperCommand::Close, GripperCommand::Open] {
            let (mut sup_bad, _, _) = make_sup(Some(0.30), -1.0);
            let ep = sup_bad.safety.epoch_id();
            let prev_targets = sup_bad.target_positions.clone();
            let prev_releasing = sup_bad.releasing;
            let err = { let s = sup_bad.current_admission_stamp(); { let __s = s; sup_bad.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                GripperRequest { command: cmd, fraction: None, grasp: false, speed: f64::from(bad_speed), timeout_s: None, tag: None },
                ep,
            )) } };
            assert!(err.is_err(), "start_gripper accepted zero-encoding speed {bad_speed} for {cmd:?}");
            assert!(sup_bad.active_trajectory.is_none() && sup_bad.last_action.is_none());
            assert_eq!(sup_bad.releasing, prev_releasing);
            assert_eq!(sup_bad.target_positions, prev_targets);
        }

        // Direct final-writer batch with nonzero sub-quantum velocity fails closed before frame 0.
        let (mut d, bus, _) = rig(true);
        d.set_torque(true).unwrap();
        d.read_joint_states().unwrap();
        bus.clear_log();
        let mut t = targets(-0.5);
        t[J7].velocity = Some(bad_speed);
        assert!(d.write_joint_targets(&t).is_err(), "final writer accepted zero-encoding velocity {bad_speed}");
        assert!(bus.tx_log().is_empty(), "sent partial batch on zero-encoding velocity {bad_speed}: {:?}", bus.tx_log());
        // Hold (velocity = Some(0.0) or None) stays valid with vel_raw >= 1.
        t[J7].velocity = Some(0.0);
        d.write_joint_targets(&t).expect("hold velocity=0.0 must succeed");
        let hold_f = j7_commands(&bus.tx_log())[0];
        assert_eq!(u16::from_le_bytes([hold_f.data[4], hold_f.data[5]]), damiao::pos_force_vel_raw(0.30));
    }
    assert_eq!(damiao::pos_force_vel_raw(0.0101), 1);
    ArmConfig {
        damiao_gripper: Some(DamiaoGripperDrive { close_speed_rad_s: 0.0101, ..DamiaoGripperDrive::rebot_dm() }),
        ..ArmConfig::rebot_dm()
    }.validate().expect("0.0101 rad/s quantizes to raw 1 and must validate");
    ArmConfig {
        damiao_gripper: Some(DamiaoGripperDrive { close_speed_rad_s: 0.005, ..DamiaoGripperDrive::legacy_pos_vel() }),
        ..ArmConfig::rebot_dm()
    }.validate().expect("legacy PosVel ignores pos-force wire quantization");

    // 6. Joint max_velocity ceiling contract across config validation, servo streaming,
    //    whole-arm quintic references, and stream braking:
    //    - ArmConfig::validate rejects J7 max_velocity < 0.01 rad/s in PosForce mode.
    //    - Even if an unvalidated config sets J7 max_velocity = 0.005, streaming does NOT silently
    //      raise velocity to raw 1 (0.01 rad/s): it fails closed with 0 CAN frames sent.
    //    - With valid limits (>= 0.01 rad/s), whole-arm quintic and servo stream + braking complete
    //      without fault and emit only nonzero vel_raw (>= 1) frames.
    for bad_lim in [0.005_f32, 0.01_f32] {
        let mut cfg_bad_lim = ArmConfig::rebot_dm();
        cfg_bad_lim.limits[J7].max_velocity = bad_lim;
        assert!(cfg_bad_lim.validate().is_err(), "PosForce config accepted sub-quantum J7 max_velocity {bad_lim}");
    }
    let mut cfg_ok_lim = ArmConfig::rebot_dm();
    cfg_ok_lim.limits[J7].max_velocity = 0.0101;
    cfg_ok_lim.validate().expect("J7 max_velocity 0.0101 must validate");
    let mut cfg_pv_lim = ArmConfig { damiao_gripper: Some(DamiaoGripperDrive::legacy_pos_vel()), ..ArmConfig::rebot_dm() };
    cfg_pv_lim.limits[J7].max_velocity = 0.005;
    cfg_pv_lim.validate().expect("legacy PosVel ignores pos-force J7 max_velocity quantization");

    // Unvalidated sub-quantum J7 limit on servo stream: must NOT silently bump 0.005 -> raw 1 (0.01).
    {
        let (mut sup_lim, inner_lim, clock_lim) = make_sup(Some(0.30), -1.0);
        sup_lim.config.limits[J7].max_velocity = 0.005;
        sup_lim.config.joint_tracking = None;
        let mut tgt = sup_lim.commanded_positions.clone();
        tgt[J7] = -0.5;
        sup_lim.servo_target = Some(tgt);
        sup_lim.last_motion_frame = std::time::Instant::now();
        inner_lim.clear_log();
        clock_lim.advance(Duration::from_millis(20));
        sup_lim.tick(DT);
        let lim_tx = inner_lim.tx_log();
        let lim_arm: Vec<_> = lim_tx.iter().filter(|f| (0x101..=0x106).contains(&f.id)).collect();
        assert!(lim_arm.is_empty(), "sub-quantum J7 limit 0.005 must not send arm motion frames: {lim_tx:?}");
        let lim_j7 = j7_commands(&lim_tx);
        assert_eq!(lim_j7.len(), 1, "expected 1 stationary vel_raw=0 hold frame from R1 tick epilogue: {lim_j7:?}");
        let lim_pos = f32::from_le_bytes(lim_j7[0].data[0..4].try_into().unwrap());
        let lim_vel = u16::from_le_bytes([lim_j7[0].data[4], lim_j7[0].data[5]]);
        assert!((lim_pos - (-1.0)).abs() < 1e-3, "invalid target -0.5 must not reach wire: {lim_pos}");
        assert_eq!(lim_vel, 0, "sub-quantum J7 limit 0.005 must not be bumped to vel_raw >= 1: {lim_j7:?}");
        assert!(sup_lim.safety.state().is_stopped(), "expected fault on unrepresentable stream ceiling");
    }

    // Valid J7 limit (2.0 rad/s): whole-arm quintic (jog) moving J7 and servo stream + stream
    // braking both emit exclusively vel_raw >= 1 (zero faults, zero vel_raw == 0 frames).
    {
        let (mut sup_qnt, inner_qnt, clock_qnt) = make_sup(Some(0.30), -1.0);
        sup_qnt.config.joint_tracking = None;
        let ep = sup_qnt.safety.epoch_id();
        let mut goal = sup_qnt.commanded_positions.clone();
        goal[J7] = -0.8;
        inner_qnt.clear_log();
        let (_, id, _) = { let s = sup_qnt.current_admission_stamp(); { let __s = s; sup_qnt.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::jog_action(__a, goal, Some(1.0), Some(ep), "jog")) } }.unwrap();
        let a = run_to_end(&mut sup_qnt, &clock_qnt, id, 5.0);
        assert_eq!(a.state, "done", "whole-arm quintic moving J7 failed: {a:?}");
        let qnt_raws: Vec<u16> = j7_commands(&inner_qnt.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!qnt_raws.is_empty());
        assert!(qnt_raws.iter().all(|&r| (1..=damiao::pos_force_vel_raw(0.30)).contains(&r)),
            "quintic emitted invalid vel_raw: {qnt_raws:?}");

        // Servo stream moving J7 followed by stream drop -> stream braking to 0.0.
        let mut tgt = sup_qnt.commanded_positions.clone();
        tgt[J7] = -0.5;
        sup_qnt.servo_target = Some(tgt);
        sup_qnt.last_motion_frame = std::time::Instant::now();
        inner_qnt.clear_log();
        for _ in 0..10 {
            clock_qnt.advance(Duration::from_millis(20));
            sup_qnt.tick(DT);
            assert!(!sup_qnt.safety.state().is_stopped(), "servo stream faulted: {:?}", sup_qnt.safety.state());
        }
        sup_qnt.servo_target = None; // trigger stream braking
        for _ in 0..20 {
            clock_qnt.advance(Duration::from_millis(20));
            sup_qnt.tick(DT);
            assert!(!sup_qnt.safety.state().is_stopped(), "stream braking faulted: {:?}", sup_qnt.safety.state());
        }
        assert_eq!(sup_qnt.commanded_velocities[J7], 0.0, "stream braking did not come to rest");
        let stream_raws: Vec<u16> = j7_commands(&inner_qnt.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!stream_raws.is_empty());
        assert!(stream_raws.iter().all(|&r| (1..=damiao::pos_force_vel_raw(0.30)).contains(&r)),
            "servo stream/braking emitted invalid vel_raw: {stream_raws:?}");
    }

    // 7. Zero-velocity position targets (grasp squeeze, settle, and idle holds) must respect the
    //    active authorized speed ceiling and never jump to close_speed_rad_s (0.30 -> raw 30).
    {
        // 7a. Low-speed grasp (request.speed = 0.025 -> raw 2 = 0.02 rad/s) hitting an object stop:
        //     travel, contact, squeeze (v == 0.0 with displaced target), settle, and the final
        //     completion tick all stay in 1..=2 (never jumping to close_speed_rad_s raw 30).
        let (mut sup_g, inner_g, clock_g) = make_sup(Some(0.30), -0.60);
        inner_g.with(|s| s.motors[J7].stop_at = Some(-0.50));
        inner_g.clear_log();
        let ep = sup_g.safety.epoch_id();
        let (gid, _) = { let s = sup_g.current_admission_stamp(); { let __s = s; sup_g.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 0.025, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let ga = run_to_end(&mut sup_g, &clock_g, gid, 15.0);
        assert_eq!((ga.state.as_str(), ga.holding), ("done", Some(true)), "low-speed grasp failed: {ga:?}");
        let grasp_raws: Vec<u16> = j7_commands(&inner_g.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!grasp_raws.is_empty());
        assert!(grasp_raws.iter().all(|&r| (1..=2).contains(&r)),
            "low-speed grasp squeeze/settle exceeded requested raw 2: {grasp_raws:?}");
        assert!(grasp_raws.contains(&2));

        // 7a-post. Persistent post-completion hold + object yield + autonomous driver recovery:
        //          retained squeeze target must stay at raw 1..=2 across idle ticks, when the
        //          held object yields, and during a 60 ms feedback-gap recovery hold.
        inner_g.clear_log();
        for _ in 0..15 {
            clock_g.advance(Duration::from_millis(20));
            sup_g.tick(DT);
        }
        // Object yields: jaw now chases the retained squeeze target at <= 0.02 rad/s (raw 2).
        inner_g.with(|s| s.motors[J7].stop_at = None);
        for _ in 0..15 {
            clock_g.advance(Duration::from_millis(20));
            sup_g.tick(DT);
        }
        let post_raws: Vec<u16> = j7_commands(&inner_g.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!post_raws.is_empty());
        assert!(post_raws.iter().all(|&r| (1..=2).contains(&r)),
            "post-completion hold / object yield exceeded requested raw 2: {post_raws:?}");

        // Autonomous driver recovery hold (60 ms J7 feedback gap, still <= 100 ms freshness bound)
        // during the low-speed hold stays at raw 2 (never jumps to close_speed_rad_s raw 30).
        inner_g.with(|s| s.motors[J7].mute_feedback = true);
        clock_g.advance(Duration::from_millis(60));
        inner_g.with(|s| for i in 0..6 { s.push_feedback(i); });
        inner_g.clear_log();
        sup_g.tick(DT);
        let rec_low_raws: Vec<u16> = j7_commands(&inner_g.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!rec_low_raws.is_empty(), "expected recovery hold frame at 60 ms");
        assert!(rec_low_raws.iter().all(|&r| (1..=2).contains(&r)),
            "autonomous recovery bypassed low-speed ceiling raw 2: {rec_low_raws:?}");

        // Subsequent explicit Open at 1.0 rad/s replaces the low-speed hold ceiling.
        inner_g.with(|s| { s.motors[J7].mute_feedback = false; s.push_all_feedback(); });
        sup_g.tick(DT);
        inner_g.clear_log();
        let ep_open = sup_g.safety.epoch_id();
        let (oid, _) = { let s = sup_g.current_admission_stamp(); { let __s = s; sup_g.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Open, fraction: None, grasp: false, speed: 1.0, timeout_s: None, tag: None },
            ep_open,
        )) } }.unwrap();
        let oa = run_to_end(&mut sup_g, &clock_g, oid, 10.0);
        assert_eq!(oa.state, "done", "{oa:?}");
        let open_raws: Vec<u16> = j7_commands(&inner_g.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(open_raws.contains(&100), "subsequent Open stayed stuck at old hold ceiling: {open_raws:?}");

        // 7b. Joint ceiling below close_speed_rad_s (0.15 < 0.30): gripper_drive_from_profile
        //     caps close_speed_rad_s to 0.15, idle holds use raw 15, AND autonomous driver
        //     recovery at 60 ms stays at raw 15 (never jumps to raw 30).
        let mut cfg_15 = ArmConfig::rebot_dm();
        cfg_15.limits[J7].max_velocity = 0.15;
        match gripper_drive_from_profile(&cfg_15).unwrap() {
            Some(GripperDrive::PosForce(p)) => assert_eq!(p.close_speed_rad_s, 0.15),
            other => panic!("expected PosForce capped at 0.15, got {other:?}"),
        }
        let (mut sup_low, inner_low, clock_low) = make_sup(Some(0.30), -1.0);
        sup_low.config.limits[J7].max_velocity = 0.15;
        inner_low.clear_log();
        clock_low.advance(Duration::from_millis(20));
        sup_low.tick(DT);
        let low_raws: Vec<u16> = j7_commands(&inner_low.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!low_raws.is_empty());
        assert!(low_raws.iter().all(|&r| r == 15), "zero-velocity hold bypassed J7 ceiling 0.15: {low_raws:?}");

        // Autonomous driver recovery (60 ms gap) under J7 ceiling 0.15 stays at raw 15 (not 30).
        inner_low.with(|s| s.motors[J7].mute_feedback = true);
        clock_low.advance(Duration::from_millis(60));
        inner_low.with(|s| for i in 0..6 { s.push_feedback(i); });
        inner_low.clear_log();
        sup_low.tick(DT);
        let rec_15_raws: Vec<u16> = j7_commands(&inner_low.tx_log()).iter()
            .map(|f| { assert_eq!(f.id, 0x307); u16::from_le_bytes([f.data[4], f.data[5]]) })
            .collect();
        assert!(!rec_15_raws.is_empty(), "expected recovery hold at 60 ms under 0.15 ceiling");
        assert!(rec_15_raws.iter().all(|&r| r == 15),
            "autonomous recovery bypassed J7 ceiling 0.15: {rec_15_raws:?}");

        // 7c. Unvalidated sub-quantum J7 ceiling (0.005) on a zero-velocity tick fails closed:
        //     0 arm motion frames, latches fault, and the single J7 tick-epilogue emitter sends
        //     only a stationary hold (vel_raw == 0 at measured -1.0; never bumping 0.005 to vel_raw >= 1).
        inner_low.with(|s| { s.motors[J7].mute_feedback = false; s.push_all_feedback(); });
        sup_low.tick(DT);
        sup_low.config.limits[J7].max_velocity = 0.005;
        inner_low.clear_log();
        clock_low.advance(Duration::from_millis(20));
        sup_low.tick(DT);
        let j7_7c = j7_commands(&inner_low.tx_log());
        assert_eq!(j7_7c.len(), 1, "single J7 epilogue emitter must send 1 stationary hold: {:?}", inner_low.tx_log());
        assert_eq!(
            u16::from_le_bytes([j7_7c[0].data[4], j7_7c[0].data[5]]),
            0,
            "zero-velocity tick bypassed unrepresentable ceiling 0.005 (must hold at vel_raw=0): {:?}",
            j7_7c[0]
        );
        let hold_p_7c = f32::from_le_bytes(j7_7c[0].data[0..4].try_into().unwrap());
        assert!((hold_p_7c - (-1.0)).abs() < 1e-2, "hold pos {hold_p_7c} != measured -1.0");
        assert!(sup_low.safety.state().is_stopped());
    }

    // 8. Macro gripper waits reconcile with planned slow-close duration and overall macro deadline:
    //    - A close whose expected_duration exceeds remaining macro budget is rejected before install.
    //    - A close whose expected_duration exceeds phase_timeout_s but fits within the overall macro
    //      deadline is NOT killed at phase_timeout_s and completes cleanly.
    {
        let rt = tokio::runtime::Builder::new_current_thread().enable_time().build().unwrap();
        rt.block_on(async {
            // 8a. Close needing ~285 s inside a 60 s macro budget -> rejected before installing.
            let (sup_inner, _, _) = make_sup(Some(0.03), -5.7);
            let sup = Arc::new(armd::supervisor::ArmSupervisor::new(ArmConfig::rebot_dm()));
            let (id, stamp) = {
                let mut inner = sup.inner().write().await;
                *inner = *sup_inner;
                let ep = inner.safety.epoch_id();
                let stamp = inner.current_admission_stamp();
                ({ let __s = stamp; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_sequence_action(__a, None, ep)) }.unwrap(), stamp)
            };
            let ctx = armd::macro_action::MacroCtx {
                sup: sup.clone(),
                id,
                stamp,
                deadline: std::time::Instant::now() + Duration::from_secs(60),
                phase_timeout_s: 25.0,
                timeout_code: "GRASP_TIMEOUT",
                timeout_message: "macro timeout".into(),
            };
            let res = ctx.gripper("close", GripperCommand::Close).await;
            match res {
                Err(armd::macro_action::Stop::Fail(code, msg)) => {
                    assert_eq!(code, "GRASP_TIMEOUT");
                    assert!(msg.contains("remaining macro budget"), "{msg}");
                }
                other => panic!("expected insufficient-budget rejection, got {other:?}"),
            }
            assert!(sup.inner().read().await.active_trajectory.is_none(), "installed over-budget sub-motion");

            // 8b. Close exceeding phase_timeout_s (0.05 s) but fitting overall deadline (60 s) completes.
            let (sup_inner2, _, clock2) = make_sup(Some(0.10), -0.10);
            let sup2 = Arc::new(armd::supervisor::ArmSupervisor::new(ArmConfig::rebot_dm()));
            let (id2, stamp2) = {
                let mut inner = sup2.inner().write().await;
                *inner = *sup_inner2;
                let ep = inner.safety.epoch_id();
                let stamp = inner.current_admission_stamp();
                ({ let __s = stamp; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_sequence_action(__a, None, ep)) }.unwrap(), stamp)
            };
            let ctx2 = armd::macro_action::MacroCtx {
                sup: sup2.clone(),
                id: id2,
                stamp: stamp2,
                deadline: std::time::Instant::now() + Duration::from_secs(60),
                phase_timeout_s: 0.05, // deliberately shorter than the ~120 ms real wait
                timeout_code: "GRASP_TIMEOUT",
                timeout_message: "macro timeout".into(),
            };
            let sup_tick = sup2.clone();
            let ticker = tokio::spawn(async move {
                // Pace ticks past the 50 ms phase_timeout_s so any clamp to phase_timeout_s fails.
                for _ in 0..100 {
                    tokio::time::sleep(Duration::from_millis(2)).await;
                    clock2.advance(Duration::from_millis(20));
                    let mut inner = sup_tick.inner().write().await;
                    inner.tick(DT);
                    if inner.active_trajectory.is_none() && inner.measured_positions[J7].abs() < 0.05 {
                        break;
                    }
                }
            });
            let done = ctx2.gripper_move("close", 0.0).await.expect("slow macro close killed at phase_timeout_s");
            ticker.await.unwrap();
            assert!(done.gripper_gap_rad.is_some());
            assert!(sup2.inner().read().await.measured_positions[J7].abs() < 0.05);

            // 8c. pos_force open keeps timeout_s == 8.0; pos_vel close uses the unified
            //     gripper_policy.close_speed_rad_s (0.3 rad/s) with the derived 1.2x deadline;
            //     both ARE clamped to phase_timeout_s.
            for (label, speed_cfg, start_q, cmd, expect_explicit_8s) in [
                ("pos_vel_close", None, -5.7_f32, GripperCommand::Close, false),
                ("pos_force_open", Some(0.30_f32), 0.0_f32, GripperCommand::Open, true),
            ] {
                let (sup_inner3, _, _) = make_sup(speed_cfg, start_q);
                let sup3 = Arc::new(armd::supervisor::ArmSupervisor::new(ArmConfig::rebot_dm()));
                let (id3, stamp3) = {
                    let mut inner = sup3.inner().write().await;
                    *inner = *sup_inner3;
                    let ep = inner.safety.epoch_id();
                    let stamp = inner.current_admission_stamp();
                    ({ let __s = stamp; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_sequence_action(__a, None, ep)) }.unwrap(), stamp)
                };
                let ctx3 = armd::macro_action::MacroCtx {
                    sup: sup3.clone(),
                    id: id3,
                    stamp: stamp3,
                    deadline: std::time::Instant::now() + Duration::from_secs(60),
                    phase_timeout_s: 0.05,
                    timeout_code: "GRASP_TIMEOUT",
                    timeout_message: "macro timeout".into(),
                };
                let sup_watch = sup3.clone();
                let seen_timeout = Arc::new(std::sync::Mutex::new(None));
                let seen_out = seen_timeout.clone();
                let watcher = tokio::spawn(async move {
                    for _ in 0..20 {
                        if let Some(active) = &sup_watch.inner().read().await.active_trajectory {
                            if let armd::motion::Reference::Gripper(gm) = &active.reference {
                                *seen_out.lock().unwrap() = Some(gm.timeout_s);
                                break;
                            }
                        }
                        tokio::time::sleep(Duration::from_millis(2)).await;
                    }
                });
                let t0 = std::time::Instant::now();
                let res = ctx3.gripper(label, cmd).await;
                watcher.await.unwrap();
                assert!(t0.elapsed() < Duration::from_secs(1), "{label} was not clamped to phase_timeout_s");
                let got_timeout = *seen_timeout.lock().unwrap();
                if expect_explicit_8s {
                    assert_eq!(got_timeout, Some(8.0), "{label} did not keep timeout_s == 8.0");
                } else {
                    let t = got_timeout.expect("pos_vel_close timeout observed");
                    let min_t = armd::motion::GRIPPER_TRAVEL_TIME_FACTOR * (5.7 / 0.3);
                    assert!(
                        t >= min_t && t <= armd::motion::GRIPPER_MAX_DEFAULT_TIMEOUT_S,
                        "{label}: expected unified derived deadline in [{min_t:.2}, {}], got {t:.2}",
                        armd::motion::GRIPPER_MAX_DEFAULT_TIMEOUT_S
                    );
                }
                match res {
                    Err(armd::macro_action::Stop::Fail(code, _)) => assert_eq!(code, "GRASP_TIMEOUT", "{label}"),
                    other => panic!("{label}: expected GRASP_TIMEOUT at phase_timeout_s, got {other:?}"),
                }
            }

            // 8c-min. Unified closing speed: macro closes use min(gripper_policy.close_speed_rad_s,
            //         damiao_gripper.close_speed_rad_s) quantized to 0.01 rad/s in both orderings.
            for (policy_speed, damiao_speed, expect_planned) in [
                (0.20_f32, 0.30_f32, 0.20_f64),
                (0.30_f32, 0.259_f32, 0.25_f64),
            ] {
                let (mut sup_m, _, _) = make_sup(Some(damiao_speed), -1.0);
                sup_m.config.gripper_policy.as_mut().unwrap().close_speed_rad_s = Some(policy_speed);
                assert!((sup_m.effective_planned_close_speed() - expect_planned).abs() < 1e-9);
                let ep = sup_m.safety.epoch_id();
                let stamp = sup_m.current_admission_stamp();
                let adm_seq = sup_m.check_admission(stamp).unwrap();
                let id_m = SupervisorInner::begin_sequence_action(adm_seq, None, ep).unwrap();
                let req = GripperRequest {
                    command: GripperCommand::Close,
                    fraction: None,
                    grasp: true,
                    speed: f64::from(policy_speed),
                    timeout_s: None,
                    tag: None,
                };
                let adm_g = sup_m.check_admission(stamp.for_macro_child()).unwrap();
                SupervisorInner::start_macro_gripper_within(adm_g, id_m, req, Some(60.0), true).unwrap();
                match &sup_m.active_trajectory.as_ref().unwrap().reference {
                    armd::motion::Reference::Gripper(gm) => {
                        assert!((gm.planned_speed - expect_planned).abs() < 1e-9,
                            "policy={policy_speed} damiao={damiao_speed}: planned_speed {} != {expect_planned}",
                            gm.planned_speed);
                    }
                    other => panic!("expected Gripper reference, got {other:?}"),
                }
            }

            // 8d. sequences::expected_duration_from_snapshot with a pos-force close step returns slow-close duration (~19 s).
            let (sup_seq, _, _) = make_sup(Some(0.30), -5.7);
            let seq_snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
                &sup_seq,
                sup_seq.current_admission_stamp(),
                std::time::Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
            );
            let seq_dur = armd::sequences::expected_duration_from_snapshot(
                &seq_snap,
                &[(0, armd::sequences::PinnedStep::Gripper { action: armd::sequences::GripperAction::Close, fraction: None })],
                1,
                false,
            );
            assert!(seq_dur >= 1.0 + 5.7 / 0.30, "expected slow pos-force sequence duration >= 20 s, got {seq_dur:.2} s");

            // 8d-explicit. Public start_macro_gripper preserves an explicit caller-supplied timeout_s
            //              even on a pos-force close.
            {
                let (mut sup_exp, _, _) = make_sup(Some(0.30), -5.7);
                let ep_exp = sup_exp.safety.epoch_id();
                let id_exp = { let s = sup_exp.current_admission_stamp(); { let __s = s; sup_exp.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_sequence_action(__a, None, ep_exp)) } }.unwrap();
                let exp_req = GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: 1.0, timeout_s: Some(2.0), tag: None };
                { let s = sup_exp.current_admission_stamp(); { let __s = s; sup_exp.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_macro_gripper(__a, id_exp, exp_req)) } }.unwrap();
                match &sup_exp.active_trajectory.as_ref().unwrap().reference {
                    armd::motion::Reference::Gripper(gm) => assert_eq!(gm.timeout_s, 2.0),
                    other => panic!("expected Gripper reference, got {other:?}"),
                }
            }

            // 8e. Remaining macro budget computed under the supervisor write lock refuses installation
            //     if the lock was held past `ctx.deadline` (pos-force close, pos-force open, pos_vel close),
            //     and direct `start_macro_gripper_within` with budget <= 0 refuses before installing.
            for (label, speed_cfg, start_q, cmd) in [
                ("pos_force_close", Some(0.30_f32), -5.7_f32, GripperCommand::Close),
                ("pos_force_open", Some(0.30_f32), 0.0_f32, GripperCommand::Open),
                ("pos_vel_close", None, -5.7_f32, GripperCommand::Close),
            ] {
                let (sup_inner_b, _, _) = make_sup(speed_cfg, start_q);
                let sup_b = Arc::new(armd::supervisor::ArmSupervisor::new(ArmConfig::rebot_dm()));
                let (id_b, stamp_b) = {
                    let mut inner = sup_inner_b;
                    let ep = inner.safety.epoch_id();
                    let stamp = inner.current_admission_stamp();
                    let id = { let __s = stamp; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::begin_sequence_action(__a, None, ep)) }.unwrap();
                    // Direct zero / negative budget checks before installing any trajectory.
                    let req = GripperRequest { command: cmd, fraction: None, grasp: false, speed: 1.0, timeout_s: Some(8.0), tag: None };
                    for bad_budget in [0.0_f64, -1.0_f64] {
                        let err = { let __s = stamp.for_macro_child(); inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_macro_gripper_within(__a, id, req.clone(), Some(bad_budget), true)) }.unwrap_err();
                        assert!(err.to_string().contains("remaining macro budget"), "{label} budget={bad_budget}: {err}");
                        assert!(inner.active_trajectory.is_none());
                        assert_ne!(inner.macro_sub(id), Some(armd::macro_action::SubState::Running));
                    }
                    *sup_b.inner().write().await = *inner;
                    (id, stamp)
                };
                let guard = sup_b.inner().write().await;
                let ctx_b = armd::macro_action::MacroCtx {
                    sup: sup_b.clone(),
                    id: id_b,
                    stamp: stamp_b,
                    deadline: std::time::Instant::now() + Duration::from_millis(40),
                    phase_timeout_s: 25.0,
                    timeout_code: "GRASP_TIMEOUT",
                    timeout_message: "macro timeout".into(),
                };
                let handle = tokio::spawn(async move { ctx_b.gripper(label, cmd).await });
                tokio::time::sleep(Duration::from_millis(80)).await;
                drop(guard);
                match handle.await.unwrap() {
                    Err(armd::macro_action::Stop::Fail(code, _)) => assert_eq!(code, "GRASP_TIMEOUT", "{label}"),
                    other => panic!("{label}: expected GRASP_TIMEOUT after held lock past deadline, got {other:?}"),
                }
                let inner_after = sup_b.inner().read().await;
                assert!(inner_after.active_trajectory.is_none(), "{label} installed trajectory past deadline");
                assert_ne!(inner_after.macro_sub(id_b), Some(armd::macro_action::SubState::Running), "{label} left sub running");
            }
        });
    }

    // 9. f64 speed quantization never rounds upward across a wire quantum via f64->f32 cast.
    for (req_speed, want_raw) in [(0.299_999_999_f64, 29u16), (0.049_999_999_f64, 4u16)] {
        assert_eq!(DamiaoGripperDrive::quantize_vel_raw_f64(req_speed), want_raw);
        let policy = ArmConfig::rebot_dm().gripper_policy.unwrap();
        let lim = ArmConfig::rebot_dm().limits[J7].clone();
        let gm = armd::motion::GripperMotion::try_with_close_speed_limit(
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: req_speed, timeout_s: None, tag: None },
            policy, lim, -1.0, J7, Some(0.30),
        ).unwrap();
        assert_eq!(gm.planned_speed, f64::from(want_raw) / 100.0);
        assert!(gm.planned_speed <= req_speed, "planned_speed {} exceeded request {}", gm.planned_speed, req_speed);
        assert!(f64::from(gm.limit.max_velocity) <= f64::from(want_raw) / 100.0);
        assert_eq!(damiao::pos_force_vel_raw(gm.wire_velocity_ceiling()), want_raw);
    }

    // 10. step_speed_f32 vs wire_speed_f32 across representative raw values, and per-frame
    //     full close (-5.7 -> 0.0) at close_speed_rad_s = 0.299 (wire raw 29 = 0.29 rad/s).
    for raw in [1u16, 2, 3, 28, 29, 30, 100, 200] {
        let step = DamiaoGripperDrive::step_speed_f32(raw);
        let wire = DamiaoGripperDrive::wire_speed_f32(raw);
        assert!(f64::from(step) <= f64::from(raw) / 100.0, "raw={raw} step={step}");
        assert_eq!(DamiaoGripperDrive::quantize_vel_raw(wire), raw, "raw={raw} wire={wire}");
        assert!(f64::from(wire) >= f64::from(raw) / 100.0, "raw={raw} wire={wire}");
    }
    {
        let (mut sup_c, inner_c, clock_c) = make_sup(Some(0.299), -5.7);
        assert_eq!(damiao::pos_force_vel_raw(0.299), 29);
        inner_c.clear_log();
        let ep_c = sup_c.safety.epoch_id();
        let (id_c, _) = { let s = sup_c.current_admission_stamp(); { let __s = s; sup_c.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: 1.0, timeout_s: None, tag: None },
            ep_c,
        )) } }.unwrap();
        let mut saw_cruise_29 = false;
        let mut frames_checked = 0usize;
        let mut done_action = None;
        for _ in 0..(25.0 / DT) as usize {
            let q_prev = sup_c.commanded_positions[J7];
            inner_c.clear_log();
            clock_c.advance(Duration::from_millis(20));
            sup_c.tick(DT);
            let q_curr = sup_c.commanded_positions[J7];
            for f in j7_commands(&inner_c.tx_log()) {
                assert_eq!(f.id, 0x307);
                let vel_raw = u16::from_le_bytes([f.data[4], f.data[5]]);
                assert!((1..=29).contains(&vel_raw), "vel_raw={vel_raw} out of 1..=29");
                assert_eq!(DamiaoGripperDrive::quantize_vel_raw(DamiaoGripperDrive::wire_speed_f32(vel_raw)), vel_raw);
                let wire_limit = f64::from(vel_raw) / 100.0;
                assert!(
                    f64::from(sup_c.commanded_velocities[J7].abs()) <= wire_limit,
                    "planner velocity {} exceeded wire_limit {} (vel_raw={vel_raw})",
                    sup_c.commanded_velocities[J7].abs(),
                    wire_limit
                );
                let step_rate = (f64::from(q_curr) - f64::from(q_prev)).abs() / DT;
                assert!(
                    step_rate <= wire_limit,
                    "stepped displacement rate {step_rate} exceeded wire_limit {wire_limit} (vel_raw={vel_raw})"
                );
                if vel_raw == 29 {
                    saw_cruise_29 = true;
                }
                frames_checked += 1;
            }
            let a = sup_c.last_action.clone().unwrap();
            assert_eq!(a.id, id_c);
            if !a.is_running() {
                done_action = Some(a);
                break;
            }
        }
        let a = done_action.expect("full close at 0.299 did not finish within 25s");
        assert_eq!(a.state, "done", "{a:?}");
        assert!(sup_c.measured_positions[J7].abs() < 0.05, "J7 ended at {}", sup_c.measured_positions[J7]);
        assert!(frames_checked > 0 && saw_cruise_29, "frames_checked={frames_checked} saw_cruise_29={saw_cruise_29}");
    }
    {
        // Grasp close (grasp: true) through contact and squeeze against a stop at -2.0 rad:
        // every 0x307 frame (accel, cruise, contact, squeeze entry, and squeeze hold) respects
        // the wire-encoded speed limit, AND the holding decision waits until the wire-stepped
        // squeeze command actually reaches the full -1.85 rad (-2.0 + 0.15) target (>= 0.52 s)
        // plus the 0.30 s settle window instead of deciding after 0.30 s short of target.
        let (mut sup_g, inner_g, clock_g) = make_sup(Some(0.299), -5.7);
        inner_g.with(|s| s.motors[J7].stop_at = Some(-2.0));
        inner_g.clear_log();
        let ep_g = sup_g.safety.epoch_id();
        let (id_g, expected_g) = { let s = sup_g.current_admission_stamp(); { let __s = s; sup_g.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 1.0, timeout_s: None, tag: None },
            ep_g,
        )) } }.unwrap();
        // expected_duration includes travel (5.7 / 0.29) + squeeze advance (0.15 / 0.29) + 0.5 + settle (0.3).
        assert!(
            expected_g >= 5.7 / 0.29 + 0.15 / 0.29 + 0.79,
            "expected_duration {expected_g:.3} s missing squeeze advance time"
        );
        let mut frames_checked = 0usize;
        let mut squeeze_start_tick: Option<usize> = None;
        let mut done_tick: Option<usize> = None;
        let mut max_cmd_q = f32::NEG_INFINITY;
        let mut done_action = None;
        for tick in 0..(25.0 / DT) as usize {
            let q_prev = sup_g.commanded_positions[J7];
            inner_g.clear_log();
            clock_g.advance(Duration::from_millis(20));
            sup_g.tick(DT);
            let q_curr = sup_g.commanded_positions[J7];
            max_cmd_q = max_cmd_q.max(q_curr);
            if squeeze_start_tick.is_none() && q_curr > -2.0 && sup_g.measured_positions[J7] <= -1.99 {
                squeeze_start_tick = Some(tick);
            }
            for f in j7_commands(&inner_g.tx_log()) {
                assert_eq!(f.id, 0x307);
                let vel_raw = u16::from_le_bytes([f.data[4], f.data[5]]);
                assert!((1..=29).contains(&vel_raw), "grasp vel_raw={vel_raw} out of 1..=29");
                let wire_limit = f64::from(vel_raw) / 100.0;
                assert!(
                    f64::from(sup_g.commanded_velocities[J7].abs()) <= wire_limit,
                    "grasp planner velocity {} exceeded wire_limit {} (vel_raw={vel_raw})",
                    sup_g.commanded_velocities[J7].abs(),
                    wire_limit
                );
                let step_rate = (f64::from(q_curr) - f64::from(q_prev)).abs() / DT;
                assert!(
                    step_rate <= wire_limit,
                    "grasp stepped displacement rate {step_rate} exceeded wire_limit {wire_limit} (vel_raw={vel_raw})"
                );
                frames_checked += 1;
            }
            let a = sup_g.last_action.clone().unwrap();
            assert_eq!(a.id, id_g);
            if !a.is_running() {
                done_tick = Some(tick);
                done_action = Some(a);
                break;
            }
        }
        let a = done_action.expect("grasp close at 0.299 did not finish within 25s");
        assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
        let sq_start = squeeze_start_tick.expect("never entered squeeze");
        let sq_dur_s = (done_tick.unwrap() - sq_start) as f64 * DT;
        assert!(
            max_cmd_q >= -1.855,
            "squeeze ended short of full -1.85 target: max_cmd_q={max_cmd_q:.4}, sq_dur_s={sq_dur_s:.2}"
        );
        assert!(
            sq_dur_s >= 0.78,
            "squeeze holding decided too early ({sq_dur_s:.2} s < ~0.52 s advance + 0.30 s settle)"
        );
        assert!(frames_checked > 0, "frames_checked={frames_checked}");

        // Pos-force opening keeps previous opening behaviour (no new wire stepping or rounding).
        let policy = ArmConfig::rebot_dm().gripper_policy.unwrap();
        let lim = ArmConfig::rebot_dm().limits[J7].clone();
        let open_gm = armd::motion::GripperMotion::try_with_close_speed_limit(
            GripperRequest { command: GripperCommand::Open, fraction: None, grasp: false, speed: 0.299, timeout_s: None, tag: None },
            policy, lim, 0.0, J7, Some(0.30),
        ).unwrap();
        assert_eq!(open_gm.planned_vel_raw, None, "opening should not enable close wire stepping");
        assert_eq!(open_gm.planned_speed, 0.299, "opening should keep requested speed without close rounding");
    }
}

#[test]
fn stalled_empty_jaw_close_c300_pattern_fails_instead_of_done() {
    use std::sync::{Arc, Mutex};
    use armd::driver::{ArmDriverError, DriverCapabilities, EnableState};
    use armd::model::{GripperPolicy, JointState};
    use armd::motion::{GripperCommand, GripperMotion, GripperRequest, StepCtx, StepStatus, GRIPPER_STOP_SHORT_RAD};
    use armd::supervisor::{HeldObject, ParkRelease, SupervisorInner};

    const DT: f64 = 0.02;

    // 1. Replay c300.json move 2: gripper_move(0.0) from -5.6401 stalls at -5.547 with ceiling
    //    torque 0.554-0.569 N·m and near-zero velocity -> must fail with GRIPPER_TIMEOUT, not done.
    struct C300StallState {
        q: [f32; 7],
        v: [f32; 7],
        tau: [f32; 7],
        enabled: EnableState,
        stall_at: Option<f32>,
        ceiling_nm: f32,
        block_open: bool,
    }
    struct C300StallDriver(Arc<Mutex<C300StallState>>);
    impl ArmDriver for C300StallDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities { velocity_feedback: true, torque_feedback: true, temperature_feedback: true,
                torque_feedforward: false, enable_feedback: true, load_feedback: false }
        }
        fn enable_state(&self) -> EnableState { self.0.lock().unwrap().enabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); 7] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let s = self.0.lock().unwrap();
            Ok((0..7).map(|i| JointState { position: s.q[i], velocity: s.v[i], torque: s.tau[i], temperature: 30.0 }).collect())
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            let mut s = self.0.lock().unwrap();
            for (i, t) in targets.iter().enumerate().take(7) {
                if i != J7 { s.q[i] = t.position; s.v[i] = 0.0; continue; }
                let delta = t.position - s.q[J7];
                if s.block_open && delta < -1e-4 {
                    s.v[J7] = -0.007;
                    s.tau[J7] = -s.ceiling_nm;
                    continue;
                }
                if let Some(stop) = s.stall_at {
                    if delta > 0.0 && s.q[J7] + delta.min(0.30 * DT as f32) >= stop {
                        s.q[J7] = stop;
                        s.v[J7] = -0.007;
                        s.tau[J7] = s.ceiling_nm;
                        continue;
                    }
                }
                let step = delta.clamp(-0.30 * DT as f32, 0.30 * DT as f32);
                s.q[J7] += step;
                s.v[J7] = step / DT as f32;
                s.tau[J7] = if step.abs() > 1e-4 { 0.35 * step.signum() } else { 0.0 };
            }
            Ok(())
        }
        fn set_torque(&mut self, on: bool) -> Result<(), ArmDriverError> {
            self.0.lock().unwrap().enabled = if on { EnableState::Enabled } else { EnableState::Disabled };
            Ok(())
        }
    }

    let state = Arc::new(Mutex::new(C300StallState {
        q: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -5.6401],
        v: [0.0; 7],
        tau: [0.0; 7],
        enabled: EnableState::Disabled,
        stall_at: Some(-5.547),
        ceiling_nm: 0.564, // c300.json plateau 0.554-0.569 N·m
        block_open: false,
    }));
    let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(C300StallDriver(state.clone())));
    inner.lease_enabled = false;
    inner.tick(DT);
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    let epoch = inner.safety.epoch_id();
    let req = GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: None, tag: None };
    let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a, req, epoch)) } }.unwrap();
    let mut finished = None;
    for _ in 0..200 {
        inner.tick(DT);
        let a = inner.last_action.clone().unwrap();
        if !a.is_running() { finished = Some(a); break; }
    }
    let a = finished.expect("stalled c300 close must finish on stall");
    assert_eq!(a.id, id);
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("GRIPPER_TIMEOUT")), "{a:?}");
    assert!(a.message.as_deref().unwrap_or("").contains("stalled short of target"), "{a:?}");
    assert!(inner.gripper_stalled && inner.gripper_stall_sign > 0.0);
    assert!((inner.commanded_positions[J7] - (-5.547)).abs() < 1e-3, "held at {}", inner.commanded_positions[J7]);

    // 2. Grasp close (grasp=true) hitting the same stalled ceiling torque keeps its contact=holding semantics.
    let grasp_state = Arc::new(Mutex::new(C300StallState {
        q: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -5.0],
        v: [0.0; 7],
        tau: [0.0; 7],
        enabled: EnableState::Disabled,
        stall_at: Some(-3.0),
        ceiling_nm: 0.564,
        block_open: false,
    }));
    let mut grasp_sup = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(C300StallDriver(grasp_state)));
    grasp_sup.lease_enabled = false;
    grasp_sup.tick(DT);
    { let __s = grasp_sup.current_admission_stamp(); grasp_sup.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    let ep = grasp_sup.safety.epoch_id();
    let (gid, _) = { let s = grasp_sup.current_admission_stamp(); { let __s = s; grasp_sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
        GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 1.0, timeout_s: None, tag: None }, ep
    )) } }.unwrap();
    let mut ga = None;
    for _ in 0..800 {
        grasp_sup.tick(DT);
        let a = grasp_sup.last_action.clone().unwrap();
        if !a.is_running() { ga = Some(a); break; }
    }
    let ga = ga.expect("grasp close finished");
    assert_eq!(ga.id, gid);
    assert_eq!((ga.state.as_str(), ga.holding), ("done", Some(true)), "{ga:?}");

    // 3. Direct GripperMotion boundary checks: < 0.25 Done, == 0.25 Failed, > 0.25 Failed, NaN Failed,
    //    covering Move / Open / Close(grasp=false), while Seek stays Done.
    let policy = GripperPolicy::rebot_dm();
    let lim = ArmConfig::rebot_dm().limits[J7].clone();
    let step_stalled = |cmd: GripperCommand, frac: Option<f64>, start: f32, meas: f32, cmd_q: f32, sign: f32| {
        let req = GripperRequest { command: cmd, fraction: frac, grasp: false, speed: 1.0, timeout_s: Some(10.0), tag: None };
        let mut gm = GripperMotion::new(req, policy.clone(), lim.clone(), start, J7);
        let mut m = [0.0f32; 7];
        let mut q = [0.0f32; 7];
        m[J7] = meas;
        q[J7] = cmd_q;
        let ctx = StepCtx {
            dt: DT, time_scale: 1.0, measured: &m, measured_velocities: &[0.0; 7],
            commanded: &q, commanded_velocities: &[0.0; 7], torques: &[0.0; 7], loads: &[0.0; 7],
            feedback_fresh: true, torque_feedback: true, load_feedback: false,
            gripper_stalled: true, gripper_stall_sign: sign, gripper_force_capped: false,
        };
        gm.step(&ctx)
    };

    // Move(0.0) target = 0.0: < 0.25 -> Done; == 0.25 -> Failed; > 0.25 -> Failed; NaN -> Failed.
    let ok_short = step_stalled(GripperCommand::Move, Some(0.0), -1.0, -(GRIPPER_STOP_SHORT_RAD - 0.01), -0.24, 1.0);
    assert!(matches!(ok_short.status, StepStatus::Done { .. }), "{ok_short:?}");
    let eq_bound = step_stalled(GripperCommand::Move, Some(0.0), -1.0, -GRIPPER_STOP_SHORT_RAD, -0.25, 1.0);
    assert!(matches!(eq_bound.status, StepStatus::Failed { code: "GRIPPER_TIMEOUT", .. }), "{eq_bound:?}");
    assert!((eq_bound.positions[J7] - (-GRIPPER_STOP_SHORT_RAD)).abs() < 1e-5 && eq_bound.velocities[J7] == 0.0);
    let far_open = step_stalled(GripperCommand::Open, None, 0.0, -3.0, -3.2, -1.0);
    assert!(matches!(far_open.status, StepStatus::Failed { code: "GRIPPER_TIMEOUT", .. }), "{far_open:?}");
    assert!((far_open.positions[J7] - (-3.0)).abs() < 1e-5 && far_open.velocities[J7] == 0.0);
    let far_close = step_stalled(GripperCommand::Close, None, -5.0, -2.0, -1.8, 1.0);
    assert!(matches!(far_close.status, StepStatus::Failed { code: "GRIPPER_TIMEOUT", .. }), "{far_close:?}");
    let nan_meas = step_stalled(GripperCommand::Move, Some(0.0), -5.0, f32::NAN, -2.5, 1.0);
    assert!(matches!(nan_meas.status, StepStatus::Failed { code: "GRIPPER_TIMEOUT", .. }), "{nan_meas:?}");
    assert!((nan_meas.positions[J7] - (-2.5)).abs() < 1e-5 && nan_meas.velocities[J7] == 0.0);
    // Seek (zero_check) stalled far from +0.6 target still succeeds.
    let seek_ok = step_stalled(GripperCommand::Seek, None, -1.0, -0.3, -0.3, 1.0);
    assert!(matches!(seek_ok.status, StepStatus::Done { .. }), "{seek_ok:?}");

    // 4. Park-release stalled Opening fails without falsely clearing `held` or proceeding to Closing.
    let park_state = Arc::new(Mutex::new(C300StallState {
        q: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -2.0],
        v: [0.0; 7],
        tau: [0.0; 7],
        enabled: EnableState::Disabled,
        stall_at: None,
        ceiling_nm: 0.60,
        block_open: true,
    }));
    let mut park_sup = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(C300StallDriver(park_state)));
    park_sup.lease_enabled = false;
    park_sup.tick(DT);
    { let __s = park_sup.current_admission_stamp(); park_sup.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    park_sup.pending_normal_unload = true;
    park_sup.park_gripper_contact = true;
    park_sup.held = Some(HeldObject { label: "box".into(), spill_safe: false });
    // First tick installs ParkRelease::Opening; subsequent ticks stall while opening and abort park_release.
    for _ in 0..40 {
        park_sup.tick(DT);
        if park_sup.park_release.is_none() && park_sup.active_trajectory.is_none() && !park_sup.park_gripper_contact {
            break;
        }
    }
    assert!(park_sup.held.is_some(), "stalled park-release opening falsely cleared held");
    assert_ne!(park_sup.park_release, Some(ParkRelease::Closing), "proceeded to Closing after stalled Opening");
    assert!(park_sup.park_release.is_none() && !park_sup.park_gripper_contact);
}
