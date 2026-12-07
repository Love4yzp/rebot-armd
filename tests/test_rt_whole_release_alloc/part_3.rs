use armd::driver::rt_contract::testing::{PostReadySetup, arm_executor_stepped};


#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_tracking_position_lead_and_ramp_out_zero_alloc_zero_lock() {
    use armd::rt_core::requests::motion::{
        prepare_motion, stage_jog, stage_park, MotionConfigSnapshot, MotionPlanSnapshot,
        MotionRequest,
    };
    use armd::rt_core::rt_gate::RtReleaseGate;
    use armd::safety::SafetyState;
    use armd::tracking::{JointTrackingConfig, JointTrackingJoint, TrackingStrategy};

    let mut cfg = ArmConfig::rebot_dm();
    cfg.control_frequency_hz = 50;
    cfg.joint_tracking = Some(JointTrackingConfig {
        enabled: true,
        joints: vec![
            JointTrackingJoint {
                strategy: TrackingStrategy::PositionLead,
                lag_s: 0.06,
                max_lead_rad: 0.03,
                ..Default::default()
            };
            6
        ],
    });
    let dof = cfg.dof;
    let clock = ScriptedClock::new();
    let (drv, _fail_en) = WakeDriver::new(dof, Duration::from_millis(4), Some(Arc::clone(&clock)));
    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.register_ws_connection(1).await.unwrap();
    let motion_cfg = {
        let inner = sup.inner().read().await;
        Arc::new(MotionConfigSnapshot::from_supervisor(&inner))
    };

    let period = Duration::from_millis(20);
    let period_ns = period.as_nanos() as u64;
    let handle = sup
        .start_executor_with_hooks(
            alloc_cfg(period),
            PersistTestHooks {
                clock: Some(clock.clone()),
                ..Default::default()
            },
        )
        .await
        .unwrap();

    // Warm up 2 releases so initial snapshot is published.
    clock.run_steps(period_ns, 2);
    wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;

    let gate = RtReleaseGate::new(&sup, &handle);
    let mut client_seq = 0u64;
    let next_auth = || {
        let s = sup.hub().latest().unwrap();
        Authority {
            lease_generation: 0,
            epoch: s.obs.epoch_id,
            stop_generation: handle.stop_requests().current(),
            config_revision: 0,
            parent_generation: 0,
        }
    };

    // 1. Enable torque with position-lead tracking enabled (seeds tracking history zero-alloc).
    let (_, en_delta) = gate.run_phase("tracking_enable_torque", || {
        let auth = next_auth();
        client_seq += 1;
        let req = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        let mut confirmed = false;
        for _ in 0..20 {
            clock.run_steps(period_ns, 1);
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == req)
            }) {
                confirmed = true;
                break;
            }
        }
        let s = sup.hub().latest().unwrap();
        ((), confirmed && s.obs.is_torqued)
    });
    assert!(en_delta.is_clean(), "enable with tracking must be zero-alloc/zero-lock: {en_delta:?}");

    // 2. Active position-lead tracking during a jog motion + residual lead ramp-out on settling.
    let (_, track_delta) = gate.run_phase("tracking_position_lead_and_ramp_out", || {
        let snap = sup.hub().latest().unwrap();
        let msnap = MotionPlanSnapshot::from_published(&snap, Arc::clone(&motion_cfg)).unwrap();
        let mut to = snap.rt.commanded_positions.clone();
        to[0] += 0.25;
        let prepared = prepare_motion(
            &msnap,
            &MotionRequest::jog(to.clone(), Some(0.5), None),
        )
        .unwrap();
        let auth = next_auth();
        client_seq += 1;
        let req = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                clock.now() + Duration::from_secs(5),
                Submit::Install(&|s: &mut PlanSlot| stage_jog(s, &prepared.slot)),
            )
            .unwrap();
        let mut completed = false;
        let mut saw_positive_lead = false;
        for _ in 0..120 {
            clock.run_steps(period_ns, 1);
            if let Some(s) = sup.hub().latest() {
                // WakeDriver sets measured q[0] = written target (nominal + lead); while moving
                // positively with PositionLead, written target exceeds nominal commanded_positions[0].
                if s.rt.positions[0] > s.rt.commanded_positions[0] + 1e-4 {
                    saw_positive_lead = true;
                }
            }
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == req)
            }) {
                completed = true;
                break;
            }
        }
        // Run additional releases at rest so any residual lead ramps out cleanly to nominal.
        clock.run_steps(period_ns, 10);
        let s_after = sup.hub().latest().unwrap();
        let reached = (s_after.rt.commanded_positions[0] - to[0]).abs() < 1e-3
            && (s_after.rt.positions[0] - to[0]).abs() < 1e-3;
        ((), completed && saw_positive_lead && reached)
    });
    assert!(
        track_delta.is_clean(),
        "tracking-active position-lead and lead ramp-out must be zero-alloc/zero-lock: {track_delta:?}"
    );

    // 3. Park with tracking active (exercises keepout_only ramp-out + park motion + disable).
    let (_, park_delta) = gate.run_phase("tracking_park_ramp_out_and_disable", || {
        let snap = sup.hub().latest().unwrap();
        let msnap = MotionPlanSnapshot::from_published(&snap, Arc::clone(&motion_cfg)).unwrap();
        let park_plan = prepare_motion(&msnap, &MotionRequest::park()).unwrap();
        let auth = next_auth();
        client_seq += 1;
        let r_park = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                client_seq,
                auth,
                clock.now() + Duration::from_secs(10),
                Submit::InstallPark(&|s: &mut PlanSlot| stage_park(s, &park_plan.slot)),
            )
            .unwrap();
        let mut park_done = false;
        for _ in 0..320 {
            clock.run_steps(period_ns, 2);
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == r_park)
            }) {
                park_done = true;
                break;
            }
        }
        let s_after = sup.hub().latest().unwrap();
        let parked_ok =
            park_done && !s_after.obs.is_torqued && s_after.obs.safety_state == SafetyState::Idle;
        ((), parked_ok)
    });
    assert!(
        park_delta.is_clean(),
        "park with tracking active must be zero-alloc/zero-lock: {park_delta:?}"
    );

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_counts_enabled_post_publish_delay_once_hook_lock() {
    use armd::rt_core::rt_gate::RtReleaseGate;
    let clock = ScriptedClock::new();
    let (drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    let period_ns = 10_000_000u64;
    let delay_hook = Arc::new(Mutex::new(Some(Duration::from_micros(50))));
    let handle = sup
        .start_executor_with_hooks(
            alloc_cfg(Duration::from_nanos(period_ns)),
            PersistTestHooks {
                clock: Some(clock.clone()),
                post_publish_delay_once: Some(Arc::clone(&delay_hook)),
                ..Default::default()
            },
        )
        .await
        .unwrap();

    let gate = RtReleaseGate::new(&sup, &handle);
    let guard = gate.begin_phase("post_publish_delay_once_enabled");
    clock.run_steps(period_ns, 2);
    let delta = guard.finish();
    assert!(
        !delta.is_clean(),
        "enabled post_publish_delay_once test-hook mutex must be caught by RT gate"
    );
    assert!(
        delta.rt_lock_attempts >= 2,
        "expected >= 2 recorded RT lock attempts across 2 releases with enabled hook, got {}",
        delta.rt_lock_attempts
    );
    assert!(
        handle.stats().rt_lock_attempts.load(Ordering::Acquire) >= 2,
        "executor stats must record RT lock attempts when post_publish_delay_once is enabled"
    );

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_tracking_rejection_braking_fallback_ramp_zero_alloc_zero_lock() {
    use armd::rt_core::rt_gate::RtReleaseGate;
    use armd::tracking::{
        JointTrackingConfig, JointTrackingJoint, TrackingHistoryState,
        TrackingStrategy,
    };

    let clock = ScriptedClock::new();
    let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
    drv.q[0] = 0.10;
    let mut cfg = ArmConfig::rebot_dm();
    cfg.joint_tracking = Some(JointTrackingConfig {
        enabled: true,
        joints: (0..6)
            .map(|_| JointTrackingJoint {
                strategy: TrackingStrategy::PositionLead,
                lag_s: 0.08,
                max_lead_rad: 0.03,
                ..Default::default()
            })
            .collect(),
    });
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    // Seed rejection braking after normal torque enable, before measuring the
    // releases that advance and complete the fallback ramp.
    let setup = PostReadySetup::new(move |inner, _| {
        let q_start = vec![0.10f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let v_start = vec![0.50f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q_hold = vec![0.0f32; 7];
        inner.commanded_positions = q_start.clone();
        inner.target_positions = q_start.clone();
        inner.measured_positions = q_start.clone();
        inner.commanded_velocities = v_start.clone();
        inner.tracking.record_issued_in_place(&q_start, &v_start, None, None);
        inner.tracking.history_state = TrackingHistoryState::Issued;
        inner.tracking.fallback_ramp = Some(inner.tracking.build_fallback_ramp(&q_hold, false, &cfg.limits));
    });
    let period_ns = 20_000_000u64;
    let handle = sup
        .start_executor_with_hooks(
            alloc_cfg(Duration::from_nanos(period_ns)),
            PersistTestHooks {
                clock: Some(clock.clone()),
                after_release_fixture_setup: Some(setup.hook()),
                ..Default::default()
            },
        )
        .await
        .unwrap();

    arm_executor_stepped(&handle, || clock.run_steps(period_ns, 1)).await;
    setup.apply_stepped(|| clock.run_steps(period_ns, 1));

    let gate = RtReleaseGate::new(&sup, &handle);
    let (_, delta) = gate.run_phase("tracking_rejection_braking_fallback_ramp", || {
        let mut saw_braking_step = false;
        let mut prev_q0 = 0.10f32;
        for _ in 0..40 {
            clock.run_steps(period_ns, 1);
            if let Some(s) = sup.hub().latest() {
                if (s.rt.commanded_positions[0] - prev_q0).abs() > 1e-4 {
                    saw_braking_step = true;
                }
                prev_q0 = s.rt.commanded_positions[0];
            }
        }
        let s_end = sup.hub().latest().unwrap();
        let settled_at_hold = s_end.rt.commanded_positions[0].abs() < 0.02;
        ((), saw_braking_step && settled_at_hold)
    });
    assert!(
        delta.is_clean(),
        "tracking rejection braking fallback_ramp must be zero-alloc/zero-lock: {delta:?}"
    );

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_tracking_fallback_error_and_candidate_retry_zero_alloc_zero_lock() {
    use armd::rt_core::rt_gate::RtReleaseGate;
    use armd::tracking::{
        JointTrackingConfig, JointTrackingJoint, TrackingHistoryState,
        TrackingStrategy,
    };

    let clock = ScriptedClock::new();
    let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
    drv.q[0] = 0.10;
    let mut cfg = ArmConfig::rebot_dm();
    cfg.joint_tracking = Some(JointTrackingConfig {
        enabled: true,
        joints: (0..6)
            .map(|_| JointTrackingJoint {
                strategy: TrackingStrategy::PositionLead,
                lag_s: 0.08,
                max_lead_rad: 0.03,
                ..Default::default()
            })
            .collect(),
    });
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    // Trigger the error path in `tracking_fallback_step_into` on `armd-control`:
    // an out-of-limits hold pose with no prior issued positions yields
    // `Err(FallbackStepErr::HoldOutsideLimits { .. })`, exercising error return, tracing,
    // and `FaultDetail::formatted(FaultCode::ServoNoBrake, ...)` with zero heap allocation.
    let setup = PostReadySetup::new(move |inner, _| {
        let q_start = vec![0.10f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut q_bad_hold = vec![0.0f32; 7];
        q_bad_hold[0] = cfg.limits[0].max_position + 10.0;
        inner.commanded_positions = q_start.clone();
        inner.target_positions = q_start.clone();
        inner.measured_positions = q_start;
        inner.tracking.last_issued_positions = None;
        inner.tracking.last_issued_velocities = None;
        inner.tracking.history_state = TrackingHistoryState::Unknown;
        inner.tracking.fallback_ramp = Some(inner.tracking.build_fallback_ramp(&q_bad_hold, false, &cfg.limits));
    });
    let period_ns = 20_000_000u64;
    let handle = sup
        .start_executor_with_hooks(
            alloc_cfg(Duration::from_nanos(period_ns)),
            PersistTestHooks {
                clock: Some(clock.clone()),
                after_release_fixture_setup: Some(setup.hook()),
                ..Default::default()
            },
        )
        .await
        .unwrap();

    arm_executor_stepped(&handle, || clock.run_steps(period_ns, 1)).await;
    setup.apply_stepped(|| clock.run_steps(period_ns, 1));

    let gate = RtReleaseGate::new(&sup, &handle);
    let (_, delta) = gate.run_phase("tracking_fallback_error_zero_alloc", || {
        let mut saw_fault = false;
        for _ in 0..5 {
            clock.run_steps(period_ns, 1);
            if let Some(s) = sup.hub().latest() {
                if matches!(s.obs.safety_state, armd::safety::SafetyState::Fault(_)) {
                    saw_fault = true;
                    break;
                }
            }
        }
        ((), saw_fault)
    });
    assert!(
        delta.is_clean(),
        "tracking fallback error path must be zero-alloc/zero-lock: {delta:?}"
    );

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_tracking_fallback_full_workspace_sweep_and_rejection_zero_alloc_zero_lock() {
    use armd::model::WorkspacePolicy;
    use armd::rt_core::rt_gate::RtReleaseGate;
    use armd::tracking::{
        JointTrackingConfig, JointTrackingJoint, TrackingHistoryState,
        TrackingStrategy,
    };

    // Part A: Full workspace (17 points × 8 constraints, exercising inline `end_locals`
    // capacity > 16). Braking stays ~0.8 mm below a keep-out box, forcing adaptive
    // subdivision in the RT fallback sweep.
    {
        let clock = ScriptedClock::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        let q_start = vec![0.10f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let v_start = vec![0.40f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q_hold = vec![0.0f32; 7];
        drv.q[..7].copy_from_slice(&q_start);

        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount.offset_m = None;
        let pose_start = cfg.arm_model.frames_f32(&q_start).unwrap().end;
        let pose_hold = cfg.arm_model.frames_f32(&q_hold).unwrap().end;
        let min_z = pose_start.p[2].min(pose_hold.p[2]) as f32;
        // 16 configured check points + end_origin = 17 points.
        let check_points: Vec<[f32; 3]> = (0..16)
            .map(|i| [0.001 * i as f32, 0.0, 0.0])
            .collect();
        let max_z = check_points
            .iter()
            .flat_map(|p| [&pose_start, &pose_hold].map(|pose| pose.transform_point(&p.map(f64::from))[2]))
            .fold(pose_start.p[2].max(pose_hold.p[2]), f64::max);
        cfg.workspace = Some(WorkspacePolicy {
            floor_z_m: min_z - 0.10,
            box_min_m: [-1.5, -1.5, min_z - 0.5],
            box_max_m: [1.5, 1.5, 1.5],
            max_reach_m: None,
            check_points_end_m: check_points,
            keepout_boxes: vec![armd::model::KeepoutBox {
                name: "braking_ceiling".into(),
                min_m: [-1.0, -1.0, (max_z + 0.0008) as f32],
                max_m: [1.0, 1.0, (max_z + 0.10) as f32],
            }],
            link_capsules: vec![],
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: vec![],
        });
        cfg.joint_tracking = Some(JointTrackingConfig {
            enabled: true,
            joints: (0..6)
                .map(|_| JointTrackingJoint {
                    strategy: TrackingStrategy::PositionLead,
                    lag_s: 0.08,
                    max_lead_rad: 0.03,
                    ..Default::default()
                })
                .collect(),
        });

        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let (q_start_seed, v_start_seed, q_hold_seed) =
            (q_start.clone(), v_start.clone(), q_hold.clone());
        let setup = PostReadySetup::new(move |inner, _| {
            inner.commanded_positions = q_start_seed.clone();
            inner.target_positions = q_start_seed.clone();
            inner.measured_positions = q_start_seed.clone();
            inner.commanded_velocities = v_start_seed.clone();
            inner.tracking.record_issued_in_place(&q_start_seed, &v_start_seed, None, None);
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.tracking.fallback_ramp = Some(inner.tracking.build_fallback_ramp(&q_hold_seed, false, &cfg.limits));
        });

        let period_ns = 20_000_000u64;
        let handle = sup
            .start_executor_with_hooks(
                alloc_cfg(Duration::from_nanos(period_ns)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    after_release_fixture_setup: Some(setup.hook()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();

        arm_executor_stepped(&handle, || clock.run_steps(period_ns, 1)).await;
        setup.apply_stepped(|| clock.run_steps(period_ns, 1));

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((saw_step, first_step_q, settled_at_hold, safety_state), delta) =
            gate.run_phase("tracking_fallback_full_ws_subdivision", || {
                let mut saw_step = false;
                let mut first_step_q: Option<Vec<f32>> = None;
                let mut prev_q0 = q_start[0];
                for _ in 0..40 {
                    clock.run_steps(period_ns, 1);
                    if let Some(s) = sup.hub().latest() {
                        if (s.rt.commanded_positions[0] - prev_q0).abs() > 1e-4 {
                            saw_step = true;
                            if first_step_q.is_none() {
                                first_step_q = Some(s.rt.commanded_positions.clone());
                            }
                        }
                        prev_q0 = s.rt.commanded_positions[0];
                    }
                }
                let s_end = sup.hub().latest().unwrap();
                let settled_at_hold = s_end.rt.commanded_positions[0].abs() < 0.02;
                let safety_state = s_end.obs.safety_state.clone();
                (
                    (saw_step, first_step_q, settled_at_hold, safety_state),
                    saw_step && settled_at_hold,
                )
            });
        assert!(
            saw_step && settled_at_hold,
            "fallback braking must advance and settle at hold (saw_step={saw_step}, settled={settled_at_hold}, safety={safety_state:?}, delta={delta:?})"
        );
        assert!(
            !matches!(safety_state, armd::safety::SafetyState::Fault(_)),
            "Part A subdivision braking must not fault, got {safety_state:?}"
        );
        assert!(
            delta.is_clean(),
            "full-workspace 136-slot tracking fallback subdivision must be zero-alloc/zero-lock: {delta:?}"
        );
        // Independently verify on the exact captured first RT step that adaptive subdivision
        // consumed sweep budget (proving the subdivision loop executed during the gated phase).
        let q1 = first_step_q.expect("captured first braking step");
        let eval = armd::chain::WorkspaceEvaluator::new(
            &cfg.arm_model,
            cfg.workspace.as_ref().unwrap(),
            &cfg.camera_mount,
        );
        assert_eq!(eval.total_slots, 136);
        let mut c0 = eval.alloc_buf();
        eval.eval_into_slotbuf_rt(&q_start, &mut c0, "verify").unwrap();
        let mut min_d = eval.init_min_depths(&c0);
        let mut budget = armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK;
        let mut stack = Box::new(armd::chain::RtSweepStack::default());
        eval.sweep_linear_step_slotbuf_rt(
            &q_start,
            &q1,
            &c0,
            &mut min_d,
            &mut budget,
            armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK,
            "verify",
            "verify",
            &mut stack,
        )
        .expect("captured RT step passes workspace sweep");
        assert!(
            budget < armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK,
            "Part A captured RT step must trigger adaptive subdivision (remaining budget={budget})"
        );

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part B: Full workspace (< 256 slots) where candidate braking steps violate the workspace
    // boundary, forcing rejection detail construction (`WorkspaceFailureRt` -> `FallbackStepErr`)
    // on `armd-control` with zero heap allocations.
    {
        let clock = ScriptedClock::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        let q_start = vec![0.10f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let v_start = vec![0.40f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q_hold = vec![0.0f32; 7];
        drv.q[..7].copy_from_slice(&q_start);

        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount.offset_m = None;
        let p_start = cfg.arm_model.frames_f32(&q_start).unwrap().end.p;
        // Put a box wall directly ahead of the braking step along +J1 so `q_start` is legal
        // and every candidate braking step violates the workspace, exercising rejection details.
        let q_probe = vec![0.106f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let p_probe = cfg.arm_model.frames_f32(&q_probe).unwrap().end.p;
        let mut box_min = [-1.5f32, -1.5, -1.5];
        let mut box_max = [1.5f32, 1.5, 1.5];
        if p_probe[1] > p_start[1] {
            box_max[1] = p_start[1] as f32 + 0.0001;
        } else {
            box_min[1] = p_start[1] as f32 - 0.0001;
        }
        cfg.workspace = Some(WorkspacePolicy {
            floor_z_m: -1.5,
            box_min_m: box_min,
            box_max_m: box_max,
            max_reach_m: Some(1.5),
            check_points_end_m: vec![[0.0, 0.0, 0.0]],
            keepout_boxes: vec![],
            link_capsules: vec![],
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: vec![],
        });
        cfg.joint_tracking = Some(JointTrackingConfig {
            enabled: true,
            joints: (0..6)
                .map(|_| JointTrackingJoint {
                    strategy: TrackingStrategy::PositionLead,
                    lag_s: 0.08,
                    max_lead_rad: 0.03,
                    ..Default::default()
                })
                .collect(),
        });

        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let (q_start_seed, v_start_seed, q_hold_seed) =
            (q_start.clone(), v_start.clone(), q_hold.clone());
        let setup = PostReadySetup::new(move |inner, _| {
            inner.commanded_positions = q_start_seed.clone();
            inner.target_positions = q_start_seed.clone();
            inner.measured_positions = q_start_seed.clone();
            inner.commanded_velocities = v_start_seed.clone();
            inner.tracking.record_issued_in_place(&q_start_seed, &v_start_seed, None, None);
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.tracking.fallback_ramp = Some(inner.tracking.build_fallback_ramp(&q_hold_seed, false, &cfg.limits));
        });

        let period_ns = 20_000_000u64;
        let handle = sup
            .start_executor_with_hooks(
                alloc_cfg(Duration::from_nanos(period_ns)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    after_release_fixture_setup: Some(setup.hook()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();

        arm_executor_stepped(&handle, || clock.run_steps(period_ns, 1)).await;
        setup.apply_stepped(|| clock.run_steps(period_ns, 1));

        let gate = RtReleaseGate::new(&sup, &handle);
        let (_, delta) = gate.run_phase("tracking_fallback_full_ws_rejection", || {
            let mut saw_fault = false;
            for _ in 0..10 {
                clock.run_steps(period_ns, 1);
                if let Some(s) = sup.hub().latest() {
                    if matches!(s.obs.safety_state, armd::safety::SafetyState::Fault(_)) {
                        saw_fault = true;
                        break;
                    }
                }
            }
            ((), saw_fault)
        });
        assert!(
            delta.is_clean(),
            "full-workspace tracking fallback rejection must be zero-alloc/zero-lock: {delta:?}"
        );

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }
}
