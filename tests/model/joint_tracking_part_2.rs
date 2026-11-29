
/// M3: Revision-tagged escape depths persist across ticks, are evaluated on copies,
/// committed only after a successful write, and reject slight reversals back toward
/// an obstacle (including ratcheting by sub-WORKSPACE_EPS steps).
#[test]
fn tracking_escape_depths_persist_across_ticks() {
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    jt.joints[0].lag_s = 0.0; // isolate multi-tick escape bookkeeping cleanly
    let mut cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        joint_tracking: Some(jt),
        ..ArmConfig::rebot_dm()
    };
    cfg.limits[0].max_acceleration = 100.0;
    let q0 = INSPECT;
    // Clear link capsules & extra end points so a single keep-out half-space in z isolates
    // monotonic escape along J2 cleanly.
    let ws_mut = cfg.workspace.as_mut().unwrap();
    ws_mut.check_points_end_m = vec![[0.0, 0.0, 0.0]];
    ws_mut.link_capsules.clear();
    ws_mut.self_collision_enabled = false;
    ws_mut.self_collision_pairs.clear();
    cfg.camera_mount.offset_m = None;
    let p0 = cfg.arm_model.fk_f32(&q0).unwrap().p;
    // Find which J2 direction moves TCP upward (+z).
    let mut q_probe = q0;
    q_probe[1] += 0.05;
    let dir: f32 = if cfg.arm_model.fk_f32(&q_probe).unwrap().p[2] > p0[2] { 1.0 } else { -1.0 };
    cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
        name: "escape_box".into(),
        min_m: [-1.0, -1.0, -1.0],
        max_m: [1.0, 1.0, p0[2] as f32 + 0.025],
    });
    let ws = cfg.workspace.as_ref().unwrap();
    let d0 = cfg.arm_model.workspace_violation(&q0, ws, &cfg.camera_mount).total;
    assert!(d0 > 0.020, "start pose must be inside keep-out box, depth={d0}");

    cfg.limits[1].max_acceleration = 100.0;
    let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
    // Step outward across 3 ticks on J2 so intrusion decreases monotonically.
    let jt_ref = inner.config.joint_tracking.as_ref().unwrap().clone();
    let mut prev_depth = d0;
    for step_idx in 1..=3 {
        let mut q_step = q0;
        q_step[1] += dir * 0.008 * step_idx as f32; // 0.40 rad/s <= 0.45 rad/s planned cap
        inner.commanded_positions = q_step.to_vec();
        inner.measured_positions = q_step.to_vec();
        let out = inner.compute_position_lead_output(DT, &jt_ref).expect("escaping step must pass");
        assert!(out.sweep_evals_used <= armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK);
        let ws = inner.config.workspace.as_ref().unwrap();
        let d_now = inner.config.arm_model.workspace_violation(&out.positions, ws, &inner.config.camera_mount).total;
        assert!(d_now < prev_depth, "escape depth should decrease: {d_now} < {prev_depth}");
        prev_depth = d_now;
        // Commit as if write succeeded.
        inner.tracking.record_issued_with_ws(out.positions, out.velocities, out.ws_min_depths);
    }
    let committed_before = inner.tracking.ws_min_depths.clone().expect("escape depths committed");
    assert_eq!(committed_before.0, inner.workspace_revision);

    // Now reverse slightly back toward the obstacle in sub-WORKSPACE_EPS steps:
    // without persistent escape depths, each tiny reversal would reset min_depths and ratchet inward.
    let q_base = inner.tracking.last_issued_positions.clone().unwrap();
    let mut reversed_rejected = false;
    for k in 1..=10 {
        let mut q_rev = q_base.clone();
        q_rev[1] -= dir * 0.002 * k as f32; // tiny step back toward q0 (~0.5 mm/step)
        inner.commanded_positions = q_rev.clone();
        inner.measured_positions = q_rev;
        match inner.compute_position_lead_output(DT, &jt_ref) {
            Ok(out) => {
                inner.tracking.record_issued_with_ws(out.positions, out.velocities, out.ws_min_depths);
            }
            Err(_) => {
                reversed_rejected = true;
                // On rejection, committed escape depths must not have been mutated.
                assert_eq!(
                    inner.tracking.ws_min_depths.as_ref().unwrap().1.as_slice(),
                    committed_before.1.as_slice()
                );
                break;
            }
        }
    }
    assert!(reversed_rejected, "slight multi-tick reversal toward obstacle must be rejected");
}

/// M2: Measured-lead allowance remains active through stream braking (first stop frame,
/// timeout frame, and every braking tick) and is checked for every multiplier including 0.
#[test]
fn tracking_stream_braking_enforces_measured_lead_allowance() {
    for trigger in ["stop", "timeout"] {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        cfg.servo_max_velocity = Some(vec![Some(0.25), Some(0.25), Some(0.25), Some(1.0), Some(1.0), Some(1.0), None]);
        cfg.following_error.persistence_ms = 5_000;
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let stream_lead = inner.config.servo_max_lead_rad; // 0.20 rad
        // Pin J1 at 0.0 and stream toward +0.25 until near the boundary with positive velocity.
        drv.with(|s| s.pinned[0] = Some(0.0));
        let epoch = inner.safety.epoch_id();
        let mut reached_near = false;
        for _ in 0..80 {
            let mut tgt = inner.commanded_positions.clone();
            tgt[0] = (tgt[0] + 0.05).min(0.25);
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, tgt, epoch)) } }.unwrap();
            let obs = inner.tick(DT);
            let q_out = drv.with(|s| s.written.last().unwrap()[0].position);
            assert!(
                q_out <= obs.positions[0] + stream_lead + 1e-4,
                "{trigger}: streaming q_out {q_out} exceeded boundary {}",
                obs.positions[0] + stream_lead
            );
            if inner.commanded_positions[0] >= stream_lead - 0.025 && inner.commanded_velocities[0] > 0.02 {
                reached_near = true;
                break;
            }
        }
        assert!(reached_near, "{trigger}: failed to reach near boundary with positive velocity");
        assert!(inner.servo_stream_active);

        // Trigger stream end while velocity is still positive near the measured-lead boundary.
        if trigger == "stop" {
            inner.stop_motion();
        } else {
            inner.last_motion_frame = std::time::Instant::now() - Duration::from_secs(1);
        }

        // First stop/timeout frame and every braking frame must keep servo_stream_active
        // until velocity hits zero, and never emit q_out past q_m + servo_max_lead_rad.
        let mut saw_braking_with_stream_active = false;
        for k in 0..40 {
            let obs = inner.tick(DT);
            let q_out = drv.with(|s| s.written.last().unwrap()[0].position);
            assert!(
                q_out <= obs.positions[0] + stream_lead + 1e-4,
                "{trigger}: braking tick {k} q_out {q_out} exceeded boundary {}",
                obs.positions[0] + stream_lead
            );
            let has_residual = inner
                .tracking
                .has_residual_lead(&inner.commanded_positions, &inner.config.arm_joint_indices());
            if inner.commanded_velocities[0].abs() > 0.0 || has_residual {
                assert!(inner.servo_stream_active, "{trigger}: stream ownership dropped while braking/ramping");
                if inner.commanded_velocities[0].abs() > 0.0 {
                    saw_braking_with_stream_active = true;
                }
            } else {
                assert!(!inner.servo_stream_active, "{trigger}: stream ownership should clear after braking & ramp end");
                break;
            }
        }
        assert!(saw_braking_with_stream_active, "{trigger}: expected at least one braking tick with active velocity");
    }

    // Multiplier 0 must also be rejected if q_d itself advances past q_m + servo_max_lead_rad during braking.
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let q0 = [0.0_f32; 7];
    let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
    let stream_lead = inner.config.servo_max_lead_rad;
    inner.servo_stream_active = true;
    inner.servo_target = None; // braking
    inner.measured_positions[0] = 0.0;
    inner.commanded_positions[0] = stream_lead + 0.01;
    inner.commanded_velocities[0] = 0.02; // still advancing in + direction past boundary
    inner.tracking.record_issued(vec![stream_lead, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], vec![0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    inner.config.limits[0].max_acceleration = 100.0;
    let jt = inner.config.joint_tracking.as_ref().unwrap().clone();
    assert!(
        inner.compute_position_lead_output(DT, &jt).is_err(),
        "multiplier 0 must be rejected when advancing past measured-lead boundary during braking"
    );
}

/// M4: Validation enforces the active motion's output speed cap (planned/speed_cap,
/// servo_max_velocity) and the explicit measured-segment contract (swept keep-out on
/// q_m -> q_cand and following-error envelope).
#[test]
fn tracking_active_limits_and_measured_segment_contract() {
    // 1. Active planned speed_cap constrains output velocity: raw config limit is 2.0 rad/s,
    //    planned_max_velocity is 0.45, and speed_cap.joint_velocity_scale = 0.2 -> cap 0.09 rad/s.
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            speed_cap: Some(armd::model::SpeedCap {
                linear_mps: None,
                angular_rps: None,
                joint_velocity_scale: Some(0.2),
            }),
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        cfg.limits[0].max_acceleration = 100.0;
        let q0 = [0.0_f32; 7];
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        // The motion cap (0.09 rad/s) bounds the NOMINAL reference. The issued output may
        // exceed it by the lead's own rate, bounded by min(v_phys, v_cap + lag * a_cap)
        // (= min(2.0, 0.09 + 0.68 * 100) = 2.0 rad/s here).
        // At v_d = 0.015 rad/s, base_lead = 0.0102 rad -> 0.51 rad/s issued in one tick.
        inner.commanded_velocities[0] = 0.015;
        let jt = inner.config.joint_tracking.as_ref().unwrap().clone();
        let out = inner.compute_position_lead_output(DT, &jt).expect("lead within the output bound");
        assert_eq!(out.multiplier, 1.0);
        let v_out = ((out.positions[0] - q0[0]) as f64 / DT).abs();
        assert!((out.positions[0] - 0.0102).abs() < 1e-5, "lead {}", out.positions[0]);
        assert!(v_out <= 2.0 + 1e-4, "issued speed {v_out} exceeded the physical bound 2.0");
        // A nominal reference faster than the motion cap is rejected (nominal violation).
        inner.commanded_positions[0] = (0.10 * DT) as f32; // 0.10 rad/s > 0.09 cap
        let err = inner.compute_position_lead_output(DT, &jt).expect_err("nominal above the cap");
        assert!(format!("{err:?}").contains("nominal velocity"), "{err:?}");
    }

    // 2. Measured-segment keep-out contract: prev_q -> q_cand is clear, but q_m -> q_cand cuts a keep-out box.
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        cfg.limits[0].max_acceleration = 100.0;
        let mut q_m = INSPECT;
        let mut q_d = INSPECT;
        q_d[0] += 0.08;
        let mut q_mid = INSPECT;
        q_mid[0] += 0.04;
        let p_mid = cfg.arm_model.fk_f32(&q_mid).unwrap().p;
        // Put a small keep-out box at the midpoint between q_m and q_d (nowhere near q_d itself).
        let hb = 0.003_f32;
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "meas_chord_box".into(),
            min_m: [p_mid[0] as f32 - hb, p_mid[1] as f32 - hb, p_mid[2] as f32 - hb],
            max_m: [p_mid[0] as f32 + hb, p_mid[1] as f32 + hb, p_mid[2] as f32 + hb],
        });
        let ws = cfg.workspace.as_ref().unwrap();
        assert_eq!(cfg.arm_model.workspace_violation(&q_m, ws, &cfg.camera_mount).total, 0.0);
        assert_eq!(cfg.arm_model.workspace_violation(&q_d, ws, &cfg.camera_mount).total, 0.0);

        let (mut inner, _drv) = rig_at(cfg, &q_m, vec![0.0; 7]);
        // prev_q is already at q_d (so prev_q -> q_d has zero travel and clears keepout),
        // while q_m -> q_d sweeps across meas_chord_box!
        inner.commanded_positions = q_d.to_vec();
        inner.measured_positions = q_m.to_vec();
        inner.tracking.record_issued(q_d.to_vec(), vec![0.0; 7]);
        let jt = inner.config.joint_tracking.as_ref().unwrap().clone();
        assert!(
            inner.compute_position_lead_output(DT, &jt).is_err(),
            "measured segment q_m -> q_cand cutting a keep-out box must be rejected"
        );
        q_m[0] = q_d[0];
        inner.measured_positions = q_m.to_vec();
        assert!(inner.compute_position_lead_output(DT, &jt).is_ok());
    }

    // 3. Active servo speed cap constrains streaming output velocity.
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            servo_max_velocity: Some(vec![Some(0.10), Some(0.45), Some(0.45), Some(1.5), Some(1.5), Some(1.5), None]),
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        cfg.limits[0].max_acceleration = 100.0;
        let q0 = [0.0_f32; 7];
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        inner.servo_target = Some(vec![0.10, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        inner.servo_stream_active = true;
        inner.commanded_velocities[0] = 0.02; // base_lead = 0.0136 -> 0.68 rad/s issued > 0.10 servo cap
        let jt = inner.config.joint_tracking.as_ref().unwrap().clone();
        let out = inner.compute_position_lead_output(DT, &jt).expect("lead within the output bound");
        assert_eq!(out.multiplier, 1.0);
        let v_out = ((out.positions[0] - q0[0]) as f64 / DT).abs();
        assert!(v_out <= 2.0 + 1e-4, "streaming speed {v_out} exceeded the physical bound 2.0");
        // The nominal stream reference is still bound by servo_max_velocity.
        inner.commanded_positions[0] = (0.12 * DT) as f32;
        assert!(inner.compute_position_lead_output(DT, &jt).is_err(), "nominal above servo_max_velocity");
    }
}

/// B1: Real DamiaoArmDriver + CanTransport fake with one joint's RX delayed past 45 ms:
/// autonomous POS_VEL recovery writes are visible to tracking, suspend compensated writes
/// so the motor never receives q_m followed immediately by q_out, and resume only after
/// confirmed fresh post-recovery feedback.
#[test]
fn tracking_damiao_recovery_suspends_compensated_writes() {
    use std::collections::VecDeque;
    use armd::driver::DamiaoArmDriver;
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::transport::{CanFrame, CanTransport, TransportError};

    struct FakeDamiaoBusState {
        q: [f32; 7],
        enabled: [bool; 7],
        limits: [DamiaoLimits; 7],
        /// When true for joint i, suppresses auto-reply feedback for motor i+1.
        drop_rx: [bool; 7],
        rx_queue: VecDeque<CanFrame>,
        tx_log: Vec<CanFrame>,
    }

    impl FakeDamiaoBusState {
        fn push_feedback(&mut self, i: usize) {
            let lim = &self.limits[i];
            let p_u = damiao::float_to_uint(self.q[i], lim.p_min, lim.p_max, 16);
            let v_u = damiao::float_to_uint(0.0, lim.v_min, lim.v_max, 12);
            let t_u = damiao::float_to_uint(0.0, lim.t_min, lim.t_max, 12);
            let id = (i + 1) as u8;
            let state = if self.enabled[i] { 1u8 } else { 0u8 };
            let data = [
                (state << 4) | (id & 0x0f),
                (p_u >> 8) as u8,
                (p_u & 0xff) as u8,
                (v_u >> 4) as u8,
                (((v_u & 0x0f) << 4) | ((t_u >> 8) & 0x0f)) as u8,
                (t_u & 0xff) as u8,
                30,
                30,
            ];
            self.rx_queue.push_back(CanFrame::new_standard(0x10 + id as u16, &data).unwrap());
        }
    }

    #[derive(Clone)]
    struct FakeDamiaoCan(Arc<Mutex<FakeDamiaoBusState>>);

    impl CanTransport for FakeDamiaoCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let mut s = self.0.lock().unwrap();
            s.tx_log.push(*frame);
            if frame.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC] && (1..=7).contains(&frame.id) {
                let i = (frame.id - 1) as usize;
                s.enabled[i] = true;
                if !s.drop_rx[i] { s.push_feedback(i); }
            } else if frame.data == [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD] && (1..=7).contains(&frame.id) {
                let i = (frame.id - 1) as usize;
                s.enabled[i] = false;
                if !s.drop_rx[i] { s.push_feedback(i); }
            } else if (0x101..=0x107).contains(&frame.id) {
                let i = (frame.id - 0x101) as usize;
                let pos = f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]]);
                // First-order lag on J1 (tau = 0.68 s), instant on others.
                if i == 0 {
                    let alpha = 1.0 - (-DT / 0.68_f64).exp();
                    s.q[0] = (f64::from(s.q[0]) + (f64::from(pos) - f64::from(s.q[0])) * alpha) as f32;
                } else {
                    s.q[i] = pos;
                }
                if !s.drop_rx[i] { s.push_feedback(i); }
            } else if frame.id == 0x7FF && frame.data[2] == 0xCC {
                let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                if (1..=7).contains(&id) {
                    let i = (id - 1) as usize;
                    if !s.drop_rx[i] { s.push_feedback(i); }
                }
            } else if frame.id == 0x7FF && frame.data[2] == damiao::REG_READ && frame.data[3] == damiao::RID_CTRL_MODE {
                let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
                if (1..=7).contains(&id) {
                    let b = damiao::CTRL_MODE_POS_VEL.to_le_bytes();
                    let [lo, hi] = id.to_le_bytes();
                    s.rx_queue.push_back(
                        CanFrame::new_standard(0x10 + id, &[lo, hi, damiao::REG_READ, damiao::RID_CTRL_MODE, b[0], b[1], b[2], b[3]]).unwrap()
                    );
                }
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.0.lock().unwrap().rx_queue.pop_front().ok_or(TransportError::WouldBlock)
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
            self.0
                .lock()
                .unwrap()
                .rx_queue
                .pop_front()
                .map(|f| (f, Some(std::time::Instant::now())))
                .ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
    }

    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        workspace: None,
        joint_tracking: Some(lead_config(true, 0.68)),
        ..ArmConfig::rebot_dm()
    };
    let limits: [DamiaoLimits; 7] = std::array::from_fn(|i| cfg.damiao_ranges.as_ref().unwrap()[i].limits());
    let bus_state = Arc::new(Mutex::new(FakeDamiaoBusState {
        q: [0.0; 7],
        enabled: [false; 7],
        limits,
        drop_rx: [false; 7],
        rx_queue: VecDeque::new(),
        tx_log: Vec::new(),
    }));
    let drv = DamiaoArmDriver::new_without_timeout_check(FakeDamiaoCan(bus_state.clone()), vec![1, 2, 3, 4, 5, 6, 7])
        .with_joint_limits(limits.to_vec())
        .unwrap();
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.tick(DT);

    // Start smooth J1 quintic so active lead is being transmitted on 0x101.
    let traj = TrajectoryPlanner::plan(
        &[0.0; 7],
        &[0.0; 7],
        &[0.08, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        &[0.0; 7],
        Some(5.5),
        &inner.config.limits,
    )
    .unwrap();
    let _ = inner.safety.mark_motion_started();
    inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
    for _ in 0..100 {
        inner.tick(DT);
    }
    let q_d_before = inner.commanded_positions[0];
    let q_m_before = inner.measured_positions[0];
    let last_j1_pos = bus_state
        .lock()
        .unwrap()
        .tx_log
        .iter()
        .rev()
        .find(|f| f.id == 0x101)
        .map(|f| f32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]))
        .unwrap();
    assert!(last_j1_pos - q_d_before > 0.010, "expected active lead before delay, got {}", last_j1_pos - q_d_before);

    // Delay ONLY motor 1's RX past Damiao's 45 ms recovery threshold while keeping motors 2..7 fresh!
    bus_state.lock().unwrap().drop_rx[0] = true;
    for _ in 0..6 {
        std::thread::sleep(Duration::from_millis(20));
        // Keep J2..J7 fresh by running ticks until J1 crosses 45 ms.
        bus_state.lock().unwrap().tx_log.clear();
        inner.tick(DT);
        if inner.tracking.recovery_suspended {
            break;
        }
    }
    assert!(inner.tracking.recovery_suspended, "recovery write on J1 must suspend tracking compensation");

    // Inspect EVERY transmitted frame on the recovery tick:
    // J1 (0x101) must have received ONLY the recovery POS_VEL hold at cached q_m, NEVER followed by q_out!
    let recovery_tx: Vec<CanFrame> = bus_state.lock().unwrap().tx_log.clone();
    let j1_frames: Vec<f32> = recovery_tx
        .iter()
        .filter(|f| f.id == 0x101)
        .map(|f| f32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]))
        .collect();
    assert_eq!(j1_frames.len(), 1, "expected exactly 1 recovery frame on 0x101 (no immediate q_out), got {j1_frames:?}");
    assert!(
        (j1_frames[0] - q_m_before).abs() < 0.01,
        "recovery frame must hold cached q_m (~{q_m_before:.4}), not compensated q_out ({last_j1_pos:.4}): got {}",
        j1_frames[0]
    );
    assert!(
        !recovery_tx.iter().any(|f| (0x102..=0x107).contains(&f.id)),
        "compensated supervisor writes must be suspended during recovery"
    );

    // Release J1's RX and push a fresh feedback frame for every joint -> confirmed fresh baseline.
    {
        let mut s = bus_state.lock().unwrap();
        s.drop_rx[0] = false;
        s.tx_log.clear();
        for i in 0..7 {
            s.push_feedback(i);
        }
    }
    inner.tick(DT);
    assert!(!inner.tracking.recovery_suspended, "fresh post-recovery feedback should resume from confirmed baseline");
    let resumed_tx: Vec<CanFrame> = bus_state.lock().unwrap().tx_log.clone();
    let j1_resumed = resumed_tx
        .iter()
        .find(|f| f.id == 0x101)
        .map(|f| f32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]))
        .expect("expected resumed POS_VEL frame on 0x101");
    let q_m_now = inner.measured_positions[0];
    assert!(
        (j1_resumed - q_m_now).abs() <= 1e-4,
        "first resumed frame must match confirmed fresh baseline {q_m_now:.4}, got {j1_resumed:.4}"
    );
}

/// M1: Unknown history never bypasses validation; park, moving lease handover, and
/// torque-guard trip keep prior output and ramp residual lead out smoothly without a 1.5 rad/s step.
#[test]
fn tracking_unknown_history_and_handover_ramp_out() {
    use armd::tracking::TrackingHistoryState;

    // 1. Unknown history + zero lead must still validate (rejects stale feedback and excessive jump from q_m).
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Issued);

        // Invalidate history -> Unknown state.
        inner.tracking.invalidate();
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Unknown);
        inner.commanded_velocities.fill(0.0); // zero lead requested
        let jt = inner.config.joint_tracking.as_ref().unwrap().clone();

        // Stale feedback with unknown history must be rejected (no unvalidated nominal pass-through).
        drv.with(|s| s.feedback_age = Duration::from_millis(150));
        assert!(
            inner.compute_position_lead_output(DT, &jt).is_err(),
            "unknown history with stale feedback must fail validation"
        );

        // Fresh feedback, but nominal q_d jumps 0.05 rad from q_m (2.5 rad/s > 0.45 cap) -> rejected!
        drv.with(|s| s.feedback_age = Duration::ZERO);
        inner.measured_positions[0] = 0.0;
        inner.commanded_positions[0] = 0.05;
        assert!(
            inner.compute_position_lead_output(DT, &jt).is_err(),
            "unknown history must validate q_m -> q_d against dynamics limits even with zero lead"
        );
    }

    // 2. Park (NormalUnload) started with active +0.025 rad lead: ramps lead out smoothly
    //    (no 1.5 rad/s single-tick drop) while keeping park's floor exemption.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.20, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0; 7],
            Some(5.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..100 {
            inner.tick(DT);
        }
        let last_before_park = drv.with(|s| s.written.last().unwrap()[0].position);
        let lead_before_park = last_before_park - inner.commanded_positions[0];
        assert!(lead_before_park > 0.020, "expected active lead before park, got {lead_before_park}");

        let idx_before = drv.with(|s| s.written.len());
        inner.apply_stop_policy(StopPolicy::NormalUnload);
        assert!(inner.pending_normal_unload);
        for _ in 0..15 {
            inner.tick(DT);
            assert!(!inner.safety.state().is_stopped(), "park ramp-out should not fault: {:?}", inner.safety.state());
        }
        // Check first park write step speed relative to last_before_park: must be <= 0.45 rad/s (NO 1.5 rad/s drop!).
        let first_park_pos = drv.with(|s| s.written[idx_before][0].position);
        let first_step_vel = ((first_park_pos - last_before_park) as f64 / DT).abs();
        assert!(
            first_step_vel <= 0.45 + 1e-3,
            "park first write dropped lead too fast: {first_step_vel:.3} rad/s (before={last_before_park:.4}, first={first_park_pos:.4})"
        );
    }

    // 3. Moving lease handover (preempt_lease) with active lead ramps lead out smoothly.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        inner.lease_enabled = true;
        inner.acquire_lease("client_a").unwrap();
        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.20, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0; 7],
            Some(5.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..100 {
            inner.tick(DT);
        }
        let last_before = drv.with(|s| s.written.last().unwrap()[0].position);
        assert!(last_before - inner.commanded_positions[0] > 0.020);

        let idx_before = drv.with(|s| s.written.len());
        inner.preempt_lease("client_b", "takeover").unwrap();
        assert!(inner.handover_settling_since.is_some());
        let mut prev_pos = last_before;
        for k in 0..20 {
            inner.tick(DT);
            let pos = drv.with(|s| s.written[idx_before + k][0].position);
            let step_v = ((pos - prev_pos) as f64 / DT).abs();
            assert!(step_v <= 0.45 + 1e-3, "handover tick {k} exceeded velocity cap: {step_v:.3} rad/s");
            prev_pos = pos;
        }
    }

    // 4. Torque guard trip with active lead ramps smoothly in the relieving direction without a 1.5 rad/s step.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            torque_guard: Some(TorqueGuardPolicy { enabled: true, ratio: 0.60, persist_ms: 40, ..Default::default() }),
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -2.5];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.20, -1.167, -1.565, 1.435, 0.0, 0.0, -2.5],
            &[0.0; 7],
            Some(5.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..100 {
            inner.tick(DT);
        }
        let last_before_trip = drv.with(|s| s.written.last().unwrap()[0].position);
        assert!(last_before_trip - inner.commanded_positions[0] > 0.020);

        // Force +18.0 N·m on J1 (> 16.8 N·m threshold, sign = +1).
        drv.with(|s| s.forced_torque[0] = Some(18.0));
        let idx_trip = drv.with(|s| s.written.len());
        let mut tripped = false;
        let mut prev_pos = last_before_trip;
        for k in 0..20 {
            inner.tick(DT);
            if inner.torque_guard.hold.is_some() {
                tripped = true;
                drv.with(|s| s.forced_torque[0] = Some(5.0));
            }
            let pos = drv.with(|s| s.written[idx_trip + k][0].position);
            let step_v = ((pos - prev_pos) as f64 / DT).abs();
            assert!(step_v <= 0.45 + 1e-3, "torque-trip tick {k} exceeded velocity cap: {step_v:.3} rad/s");
            if tripped {
                assert!(pos <= prev_pos + 1e-6, "after +1 torque trip, output must not advance in +1 direction");
            }
            prev_pos = pos;
        }
        assert!(tripped, "torque guard must trip");
        assert!(inner.safety.state().is_operational(), "torque trip ramp-out must stay operational");
    }
}

/// M5: Damiao `write_modes` rejects "mode acknowledged, hold lost" (transmit or flush failure)
/// and gravity-comp handback requires fresh stationary feedback before transferring ownership.
#[test]
fn tracking_gravity_comp_handback_and_mode_switch_hold_loss() {
    use armd::driver::DamiaoArmDriver;
    use armd::protocol::damiao::{self, DamiaoLimits};
    use armd::tracking::TrackingHistoryState;
    use armd::transport::{CanFrame, CanTransport, MockCanTransport, TransportError};

    // 1. "mode acknowledged, hold lost" (both hold transmit failure and flush failure).
    struct FaultyHoldCan {
        inner: MockCanTransport,
        fail_mit_hold_tx: bool,
        fail_flush_after_mode_write: bool,
        mode_write_seen: bool,
    }
    impl CanTransport for FaultyHoldCan {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            if frame.id == 0x7FF
                && frame.data[2] == damiao::REG_WRITE
                && frame.data[3] == damiao::RID_CTRL_MODE
            {
                self.mode_write_seen = true;
            }
            if self.fail_mit_hold_tx && frame.id == 1 && frame.data != [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC] {
                return Err(TransportError::Io(std::io::Error::other("simulated hold transmit loss")));
            }
            self.inner.transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            if self.fail_flush_after_mode_write && self.mode_write_seen {
                return Err(TransportError::Io(std::io::Error::other("simulated bus flush failure")));
            }
            self.inner.flush()
        }
    }

    let make_can = |fail_mit_hold_tx: bool, fail_flush_after_mode_write: bool| -> FaultyHoldCan {
        let mut mock = MockCanTransport::new();
        let limits = DamiaoLimits::default();
        let p = damiao::float_to_uint(0.2, limits.p_min, limits.p_max, 16);
        let fb = CanFrame::new_standard(0x11, &[0x11, (p >> 8) as u8, p as u8, 0, 0, 0, 30, 30]).unwrap();
        mock.respond_to_transmit(damiao::build_enable_frame(1), fb);
        mock.respond_to_transmit(damiao::build_refresh_frame(1), fb);
        let mk_reply = |op: u8, rid: u8, bytes: [u8; 4]| {
            CanFrame::new_standard(0, &[1, 0, op, rid, bytes[0], bytes[1], bytes[2], bytes[3]]).unwrap()
        };
        mock.respond_to_transmit(
            damiao::build_read_register_frame(1, damiao::RID_CTRL_MODE),
            mk_reply(damiao::REG_READ, damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL.to_le_bytes()),
        );
        for (rid, val) in [(damiao::RID_PMAX, 12.5_f32), (damiao::RID_VMAX, 30.0), (damiao::RID_TMAX, 18.0)] {
            mock.respond_to_transmit(damiao::build_read_register_frame(1, rid), mk_reply(damiao::REG_READ, rid, val.to_le_bytes()));
        }
        for mode in [damiao::CTRL_MODE_MIT, damiao::CTRL_MODE_POS_VEL] {
            mock.respond_to_transmit(
                damiao::build_set_control_mode_frame(1, mode),
                mk_reply(damiao::REG_WRITE, damiao::RID_CTRL_MODE, mode.to_le_bytes()),
            );
        }
        FaultyHoldCan {
            inner: mock,
            fail_mit_hold_tx,
            fail_flush_after_mode_write,
            mode_write_seen: false,
        }
    };

    // Subcases A and B apply with tracking enabled (strict mode handover, set by
    // `SupervisorInner::with_driver`); A2/B2 below keep the e4f72b6 behaviour with tracking off.
    // Subcase A: mode write acks, but MIT hold transmit fails -> must reject switch!
    {
        let mut drv = DamiaoArmDriver::new_without_timeout_check(make_can(true, false), vec![1]);
        drv.set_strict_mode_handover(true);
        drv.set_torque(true).unwrap();
        let res = drv.set_joint_modes(&[JointMode::Mit], &[JointTarget::mit(0.2, 0.0, 30.0, 1.0, 0.0)]);
        assert!(drv.can_mut().mode_write_seen, "CTRL_MODE write must have been sent");
        assert!(res.is_err(), "mode acknowledged with lost hold frame must fail set_joint_modes");
        assert!(drv.joint_modes_uncertain(), "rollback also lost MIT dual-hold -> joint mode stays uncertain");
    }

    // Subcase B: mode write and hold transmit succeed, but flush fails -> must reject switch!
    {
        let mut drv = DamiaoArmDriver::new_without_timeout_check(make_can(false, true), vec![1]);
        drv.set_strict_mode_handover(true);
        drv.set_torque(true).unwrap();
        let res = drv.set_joint_modes(&[JointMode::Mit], &[JointTarget::mit(0.2, 0.0, 30.0, 1.0, 0.0)]);
        assert!(drv.can_mut().mode_write_seen, "CTRL_MODE write must have been sent before flush failure");
        assert!(res.is_err(), "mode acknowledged with failed flush must fail set_joint_modes");
        assert!(drv.joint_modes_uncertain(), "failed flush must leave joint mode uncertain");
    }

    // Review 3 T2: tracking off -> e4f72b6 behaviour: a matching mode ACK confirms the switch
    // even when the hold transmit (A2) or the flush (B2) failed. Checked on a bare driver and
    // through `SupervisorInner::with_driver` with tracking off (none / disabled) and on.
    for (fail_hold, fail_flush) in [(true, false), (false, true)] {
        let mut drv = DamiaoArmDriver::new_without_timeout_check(make_can(fail_hold, fail_flush), vec![1]);
        drv.set_torque(true).unwrap();
        let res = drv.set_joint_modes(&[JointMode::Mit], &[JointTarget::mit(0.2, 0.0, 30.0, 1.0, 0.0)]);
        assert!(drv.can_mut().mode_write_seen);
        assert!(res.is_ok(), "tracking off (hold {fail_hold}, flush {fail_flush}): e4f72b6 accepts the ACK, got {res:?}");
        assert!(!drv.joint_modes_uncertain(), "tracking off: the acknowledged mode is confirmed as in e4f72b6");

    }
    for (label, jt, strict) in [
        ("tracking none", None, false),
        ("tracking disabled", Some(JointTrackingConfig::rebot_dm()), false),
        ("tracking enabled", Some(lead_config(true, 0.68)), true),
    ] {
        let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
        let cfg = ArmConfig { joint_tracking: jt, ..ArmConfig::rebot_dm() };
        let drv = TrackingTestDriver::new(&q0, vec![0.0; 7]);
        let _inner = SupervisorInner::new(cfg).with_driver(Box::new(drv.clone()));
        assert_eq!(
            drv.with(|s| s.strict_mode_handover),
            Some(strict),
            "{label}: with_driver must select strict mode handover only with tracking enabled"
        );
    }

    // 2. Gravity-comp handback requires fresh stationary feedback before ownership transfer.
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::enter_gravity_comp(__a, Default::default())) } }.unwrap();
        assert!(inner.gravity_comp.is_some());
        inner.tick(DT);
        inner.exit_gravity_comp("REQUESTED", "test");

        // Keep measured velocity above entry_max_velocity (0.05 rad/s) past exit_hold_ms (100 ms):
        // ownership must NOT transfer back to Position/Tracking while arm is moving!
        for _ in 0..8 {
            drv.with(|s| s.v[0] = 0.20);
            inner.tick(DT);
        }
        assert!(inner.gravity_comp.is_some(), "must stay in Exiting while arm is still moving");

        // Once stationary and fresh:
        // - Tick 1: stiff MIT hold completes cleanly while stationary and schedules the handback release.
        // - Tick 2: dedicated transition release executes POS_VEL handback within its TX pass and seeds Stationary.
        // - Tick 3: tracking owns POS_VEL output, validates, and issues the confirmed stationary baseline.
        drv.with(|s| s.v[0] = 0.0);
        inner.tick(DT);
        assert!(inner.gravity_comp.is_some(), "handback must wait for the scheduled transition release after stiff hold completes");
        inner.tick(DT);
        assert!(inner.gravity_comp.is_none(), "scheduled transition release should complete handback");
        assert!(inner.safety.state().is_operational(), "clean handback must stay operational");
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Stationary);
        inner.tick(DT);
        assert_eq!(inner.tracking.history_state, TrackingHistoryState::Issued);
        let issued = inner.tracking.last_issued_positions.as_ref().expect("confirmed baseline issued");
        for i in 0..6 {
            assert!((issued[i] - q0[i]).abs() < 1e-4, "joint {i} handback target drifted: {} vs {}", issued[i], q0[i]);
        }
    }
}

/// M6: Action completion ("done") is deferred until that tick's output passes tracking
/// validation and is written to the driver. A rejected or failed final frame fails the action.
#[test]
fn tracking_defers_action_done_until_final_output_accepted() {
    let cur_gripper_frac = |inner: &SupervisorInner, q_grip: f32| -> f64 {
        let policy = inner.config.gripper_policy.as_ref().unwrap();
        f64::from(((q_grip - policy.closed_rad) / (policy.open_rad - policy.closed_rad)).clamp(0.0, 1.0))
    };
    let make_rig = || {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -0.5, -0.5, 0.5, 0.0, 0.0, -2.0];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let epoch = inner.safety.epoch_id();
        let cur_frac = cur_gripper_frac(&inner, q0[6]);
        let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                GripperRequest {
                    command: GripperCommand::Move,
                    fraction: Some(cur_frac),
                    grasp: false,
                    speed: 1.0,
                    timeout_s: Some(5.0),
                    tag: None,
                },
                epoch,
            )) } }
            .unwrap();
        (inner, drv, id, q0)
    };

    // 1. Control: measure exact tick count `done_tick` until StepStatus::Done publishes "done".
    let done_tick = {
        let (mut inner, _drv, id, _q0) = make_rig();
        let mut n = 0usize;
        for k in 1..=30 {
            let obs = inner.tick(DT);
            assert!(obs.safety_state.is_operational());
            let act = obs.action.expect("action status present");
            assert_eq!(act.id, id);
            if act.state == "done" {
                n = k;
                break;
            }
            assert_eq!(act.state, "running");
        }
        assert!(n >= 1, "control gripper action must reach done");
        n
    };

    // 2. Final frame rejected by tracking validation on the EXACT `done_tick`.
    {
        let (mut inner, _drv, id, q0) = make_rig();
        for _ in 1..done_tick {
            let obs = inner.tick(DT);
            assert_eq!(obs.action.as_ref().unwrap().state, "running");
        }
        assert!(inner.active_trajectory.is_some(), "trajectory must still be active right before done_tick");
        // Tighten joint 1 limit so tracking rejects the final tick's output with JointLimit.
        inner.config.limits[0].max_position = q0[0] - 0.05;
        let obs = inner.tick(DT);
        assert!(inner.active_trajectory.is_none(), "StepStatus::Done must have executed on done_tick");
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "rejected final frame must fault");
        let act = obs.action.expect("action status present");
        assert_eq!(act.id, id);
        assert_eq!(act.state, "failed", "action must NOT report done when final frame is rejected by tracking");
        assert!(
            obs.fault.as_ref().is_some_and(|f| f.message.contains("Joint tracking output rejected")),
            "fault must come from tracking rejection: {:?}",
            obs.fault
        );
    }

    // 3. Final frame accepted by tracking, but `driver.write_joint_targets` fails on `done_tick`.
    {
        let (mut inner, drv, id, _q0) = make_rig();
        for _ in 1..done_tick {
            let obs = inner.tick(DT);
            assert_eq!(obs.action.as_ref().unwrap().state, "running");
        }
        assert!(inner.active_trajectory.is_some(), "trajectory must still be active right before done_tick");
        drv.with(|s| s.fail_next_write = true);
        let obs = inner.tick(DT);
        assert!(inner.active_trajectory.is_none(), "StepStatus::Done must have executed on done_tick");
        assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "failed driver write must fault");
        let act = obs.action.expect("action status present");
        assert_eq!(act.id, id);
        assert_eq!(act.state, "failed", "action must NOT report done when final frame fails driver write");
    }
}
