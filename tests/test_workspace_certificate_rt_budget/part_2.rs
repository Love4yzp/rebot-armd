
/// V3: Measure `last_tick_sweep_evals` histogram over simulated near-boundary replays at K=0 (119),
/// K=1 (135), and K=4 (183) with PositionLead + fresh lagging feedback, including any braking reserve used.
#[test]
fn v3_near_boundary_sim_replay_last_tick_sweep_evals_histogram() {
    for (label, k_boxes) in [("K=0_119", 0usize), ("K=1_135", 1), ("K=4_183", 4)] {
        let q0 = INSPECT;
        let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
        let mut cfg = base_cfg();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::PositionLead;
            j.lag_s = 0.08;
            j.max_lead_rad = 0.03;
        }
        cfg.joint_tracking = Some(jt);
        let ws = cfg.workspace.as_mut().unwrap();
        // Query lowest Z and max X across all check points & link capsules at q0 so near-boundary
        // floor and wall graze ALL geometries cleanly without immediate tick-1 collision!
        let (min_z_q0, max_x_q0) = {
            let mut probe = ws.clone();
            probe.floor_z_m = -2.0;
            probe.box_max_m[0] = 2.0;
            probe.keepout_boxes.clear();
            let ev_p = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, &probe, &cfg.camera_mount, cfg.tcp_offset);
            let mut c_p = ev_p.alloc_buf();
            ev_p.eval_into(&q0, &mut c_p, "probe").unwrap();
            let min_z = (0..ev_p.num_geoms)
                .filter_map(|gi| {
                    let c = c_p.as_slice()[gi * ev_p.slots_per_geom];
                    (c > 0.01).then_some(-2.0 + c)
                })
                .fold(p0[2], f64::min);
            // Slot 4 per geom is box_max_x clearance = box_max_m[0] - x_max_geom -> x_max = 2.0 - clr.
            let max_x = (0..ev_p.num_geoms)
                .filter_map(|gi| {
                    let c = c_p.as_slice()[gi * ev_p.slots_per_geom + 4];
                    (c > 0.01).then_some(2.0 - c)
                })
                .fold(p0[0], f64::max);
            (min_z, max_x)
        };
        // Place floor 4.0 mm below lowest geometry at q0 (tight near-boundary inside grazing!)
        // and keepout box 4.0 mm beyond max_x_q0 so all geoms start clear and J1 sweep grazes it!
        // Use slow enough J1 sweep (0.45 rad over 0.9 s -> 45 ticks) with small tracking offset so
        // PositionLead runs >= 25 grazing ticks with nonzero bisections without tick-1 collision.
        ws.floor_z_m = (min_z_q0 - 0.004) as f32;
        ws.box_min_m = [-2.0, -2.0, -2.0];
        ws.box_max_m = [2.0, 2.0, 2.0];
        ws.keepout_boxes.clear();
        for bi in 0..k_boxes {
            if bi == 0 {
                ws.keepout_boxes.push(KeepoutBox {
                    name: "near_wall".into(),
                    min_m: [(max_x_q0 + 0.004) as f32, (p0[1] - 0.25) as f32, (p0[2] - 0.15) as f32],
                    max_m: [(max_x_q0 + 0.15) as f32, (p0[1] + 0.25) as f32, (p0[2] + 0.15) as f32],
                });
            } else {
                let b = 2.0 + bi as f32 * 0.15;
                ws.keepout_boxes.push(KeepoutBox { name: format!("far_{bi}"), min_m: [b; 3], max_m: [b + 0.05; 3] });
            }
        }
        let drv1 = OffsetFollowDriver::following(&q0, -0.003);
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv1));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        let s0 = inner.current_admission_stamp();
        inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.prewarm_rt_buffers();
        let caps = inner.rt_workspace_caps();
        let shared_ceiling = if k_boxes == 0 {
            caps.parity_sweep_fks
        } else {
            armd::chain::KEEPOUT_SWEEP_FK_CAP
        };
        let combined_ceiling = shared_ceiling + caps.fallback_sweep_fks;

        let mut samples_inside = Vec::new();
        let mut samples_outside = Vec::new();
        // Replay 1: parallel-to-ceiling near-boundary J1 sweep (grazing top ceiling & keepout wall)
        // with live PositionLead + lagging feedback at safe velocity (peak 0.23 <= 0.45 rad/s).
        let mut q_end = q0;
        q_end[0] += 0.25;
        let traj = armd::trajectory::TrajectoryPlanner::plan(&q0, &[0.0; 7], &q_end, &[0.0; 7], Some(2.0), &cfg.limits).unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        inner.tracking.record_issued(q0.to_vec(), vec![0.0; 7]);
        for _ in 0..40 {
            inner.begin_release_cert_budget();
            let obs = inner.tick(0.02);
            inner.end_release_cert_budget();
            samples_inside.push(inner.tracking.last_tick_sweep_evals);
            assert!(inner.tracking.last_tick_sweep_evals <= combined_ceiling);
            if matches!(obs.safety_state, SafetyState::Fault(_)) {
                eprintln!("V3({label}) inside fault at tick {}: {:?}", samples_inside.len(), obs.fault);
                break;
            }
        }
        // Replay 2: outside-start recovery sweeping upward from 4 mm below floor_z with PositionLead.
        let mut cfg2 = cfg.clone();
        cfg2.workspace.as_mut().unwrap().floor_z_m = (min_z_q0 + 0.004) as f32;
        let drv2 = OffsetFollowDriver::following(&q0, -0.003);
        let mut inner2 = SupervisorInner::new(cfg2.clone()).with_driver(Box::new(drv2));
        inner2.lease_enabled = false;
        inner2.rt_executor_owned = true;
        let s1 = inner2.current_admission_stamp();
        inner2.check_admission(s1).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner2.commanded_positions = q0.to_vec();
        inner2.measured_positions = q0.to_vec();
        inner2.target_positions = q0.to_vec();
        inner2.prewarm_rt_buffers();
        let mut q_probe = q0;
        q_probe[1] += 0.02;
        let up_sign = if cfg2.arm_model.fk_f32(&q_probe).unwrap().p[2] > p0[2] { 1.0f32 } else { -1.0f32 };
        let mut q_up = q0;
        q_up[1] += up_sign * 0.12;
        let traj2 = armd::trajectory::TrajectoryPlanner::plan(&q0, &[0.0; 7], &q_up, &[0.0; 7], Some(0.6), &cfg2.limits).unwrap();
        let _ = inner2.safety.mark_motion_started();
        inner2.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj2, None));
        inner2.tracking.record_issued(q0.to_vec(), vec![0.0; 7]);
        let mut outside_budget_fault = false;
        for _ in 0..40 {
            inner2.begin_release_cert_budget();
            let obs = inner2.tick(0.02);
            inner2.end_release_cert_budget();
            samples_outside.push(inner2.tracking.last_tick_sweep_evals);
            assert!(inner2.tracking.last_tick_sweep_evals <= combined_ceiling);
            if matches!(obs.safety_state, SafetyState::Fault(_)) {
                let fault = obs.fault.expect("outside replay fault detail");
                assert!(fault.message.contains("sweep_budget"), "V3({label}): {fault:?}");
                assert!(inner2.tracking.last_tick_sweep_evals >= caps.parity_sweep_fks);
                outside_budget_fault = true;
                break;
            }
        }
        let mut samples = samples_inside.clone();
        samples.extend_from_slice(&samples_outside);
        samples.sort_unstable();
        let n = samples.len();
        let min_v = samples[0];
        let p50 = samples[n / 2];
        let p95 = samples[(n * 95) / 100];
        let p99 = samples[(n * 99) / 100];
        let max_v = samples[n - 1];
        let max_in = samples_inside.iter().copied().max().unwrap_or(0);
        let max_out = samples_outside.iter().copied().max().unwrap_or(0);
        let b0 = samples.iter().filter(|&&v| v == 0).count();
        let b1_4 = samples.iter().filter(|&&v| (1..=4).contains(&v)).count();
        let b5_10 = samples.iter().filter(|&&v| (5..=10).contains(&v)).count();
        let b11_16 = samples.iter().filter(|&&v| (11..=16).contains(&v)).count();
        let b17_23 = samples.iter().filter(|&&v| (17..=23).contains(&v)).count();
        let b24_plus = samples.iter().filter(|&&v| v > 23).count();
        println!(
            "V3_SWEEP_HIST ({label}, cap={}): ticks={n} (in={}, out={}) min={min_v} p50={p50} p95={p95} p99={p99} max={max_v} (max_in={max_in}, max_out={max_out}) | buckets [0]={b0} [1..4]={b1_4} [5..10]={b5_10} [11..16]={b11_16} [17..23]={b17_23} [24+]={b24_plus}",
            shared_ceiling,
            samples_inside.len(),
            samples_outside.len(),
        );
        assert!(
            samples_inside.len() >= 20,
            "V3({label}): inside replay must run >= 20 ticks without tick-1 collision (got {})",
            samples_inside.len()
        );
        assert!(
            samples_outside.len() >= 10 || outside_budget_fault,
            "V3({label}): outside replay must run >= 10 ticks or exhaust the shared budget (got {})",
            samples_outside.len()
        );
        assert_eq!(b0 + b1_4 + b5_10 + b11_16 + b17_23 + b24_plus, n,
            "V3({label}): every release must appear in the histogram");
        if k_boxes == 0 {
            assert_eq!(max_in, 0, "V3({label}): inside replay needs only endpoint and point evaluations");
        } else {
            assert!(max_in > 0, "V3({label}): the grazing keep-out must exercise bisection");
        }
        assert!(max_out > 0, "V3({label}): outside recovery exercises legacy bisection");
        assert!(
            p99 <= combined_ceiling,
            "V3({label}): p99={p99} exceeded combined bisection cap {combined_ceiling}"
        );
    }
}

#[path = "../workspace_budget_support/adaptive_retry.rs"]
mod adaptive_retry;

#[path = "../workspace_budget_support/ws_retry.rs"]
mod ws_retry;

#[path = "../workspace_budget_support/candidate_caps.rs"]
mod candidate_caps;

#[path = "../workspace_budget_support/s4_clear_motion.rs"]
mod s4_clear_motion;
