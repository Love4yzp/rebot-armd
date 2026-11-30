
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rt_gate_power_static_load_tracking_paths_zero_alloc_zero_lock() {
    use armd::model::MotionLimitReason;
    use armd::power::{predict_static_holding_current_a, STATIC_LOAD_EPS_A};
    use armd::rt_core::rt_gate::RtReleaseGate;
    use armd::tracking::{
        JointTrackingConfig, JointTrackingJoint, TrackingHistoryState,
        TrackingStrategy,
    };

    // Part A: Tracking ramp-out output static-load refusal (`src/supervisor.rs` tracking output
    // gate) with `nominal_worse == true`, rolling arm joints back to `last_issued_positions` via
    // fixed stack storage and `enter_servo_static_load_hold_rt` with zero allocs/deallocs/locks.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_low = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_nom_worse = [0.0f32, -0.37, 1.4, 0.0, 0.0, 0.0, 0.0];
        let i_low = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_low).unwrap();
        let i_nom = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_nom_worse).unwrap();
        assert!(i_nom > i_low + 0.01, "expected higher static load at q_nom_worse: {i_low:.4} -> {i_nom:.4}");
        // Place cap just above `q_low` so even the first ramp-out step toward `q_nom_worse`
        // exceeds cap and `q_nom_worse` itself fails `check_static_load_tracking_output`.
        cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - i_low - 0.001;
        let budget = cfg.power_budget.clone().unwrap();
        let cap = budget.static_admission_cap_a().unwrap();
        assert!(
            predict_static_holding_current_a(&budget, &arm, &q_low).unwrap() < cap
                && predict_static_holding_current_a(&budget, &arm, &q_nom_worse).unwrap() > cap
        );

        let mut joints = vec![JointTrackingJoint::default(); cfg.arm_dof()];
        joints[1] = JointTrackingJoint {
            strategy: TrackingStrategy::PositionLead,
            lag_s: 0.05,
            max_lead_rad: 0.03,
            ..Default::default()
        };
        cfg.joint_tracking = Some(JointTrackingConfig { enabled: true, joints });

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_low);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let setup = PostReadySetup::new(move |inner, _| {
            inner.measured_positions = q_low.to_vec();
            inner.commanded_positions = q_nom_worse.to_vec();
            inner.target_positions = q_nom_worse.to_vec();
            inner.commanded_velocities = vec![0.0; 7];
            inner.tracking.record_issued_in_place(&q_low, &[0.0; 7], None, None);
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.servo_stream_active = true;
            inner.prewarm_rt_buffers();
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
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((saw_power_limit, cmd_q, obs_dbg), delta) =
            gate.run_phase("power_static_load_tracking_servo_nominal_worse", || {
                let mut saw_power_limit = false;
                for _ in 0..4 {
                    clock.run_steps(period_ns, 1);
                    if let Some(s) = sup.hub().latest() {
                        if s.obs.motion_limit.as_ref().map(|m| m.reason)
                            == Some(MotionLimitReason::Power)
                        {
                            saw_power_limit = true;
                        }
                    }
                }
                let s = sup.hub().latest().unwrap();
                let cmd_q = s.rt.commanded_positions.clone();
                let obs_dbg = format!(
                    "safety={:?} motion_limit={:?} torqued={} cmd_j2={:.5}",
                    s.obs.safety_state,
                    s.obs.motion_limit,
                    s.obs.is_torqued,
                    cmd_q[1]
                );
                ((saw_power_limit, cmd_q, obs_dbg), saw_power_limit)
            });
        assert!(saw_power_limit, "expected MotionLimitReason::Power on tracking static-load refusal ({obs_dbg})");
        assert!(
            delta.is_clean(),
            "tracking static-load refusal (nominal_worse) must be zero-alloc/zero-lock: {delta:?}"
        );
        assert!(
            (cmd_q[1] - q_low[1]).abs() < 1e-4,
            "nominal_worse must roll commanded J2 back to last_issued_positions ({:.4}), got {:.4} ({obs_dbg})",
            q_low[1],
            cmd_q[1]
        );
        let frames = wire_log.frames();
        assert!(!frames.is_empty(), "Part A must emit safe hold frames on the wire");
        for (idx, frame) in frames.iter().enumerate() {
            assert!(
                (frame[1] - q_low[1]).abs() < 1e-4,
                "Part A wire frame #{idx} must hold q_low J2 ({:.4}), got {:.4}",
                q_low[1],
                frame[1]
            );
            let a = predict_static_holding_current_a(&budget, &arm, frame).unwrap();
            assert!(
                a <= cap + STATIC_LOAD_EPS_A,
                "Part A wire frame #{idx} exceeded static cap: {a:.4} A > {cap:.4} A"
            );
        }

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part B: Planned jog (`Submit::Install` with real `action_id`) where nominal trajectory stays
    // strictly below cap on EVERY release while position-lead tracking output exceeds cap,
    // invoking `abort_planned_motion_static_load_rt(Some(action_id))` on `armd-control` with zero
    // allocs. Directly verifies every wire-written frame (including the refusal release itself)
    // and proves the nominal planned-step gate never tripped.
    {
        use armd::rt_core::requests::motion::{
            prepare_motion, stage_jog, MotionConfigSnapshot, MotionPlanSnapshot, MotionRequest,
        };

        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        if let Some(ws) = cfg.workspace.as_mut() {
            ws.floor_z_m = -1.5;
            ws.box_min_m = [-1.5, -1.5, -1.5];
            ws.box_max_m = [1.5, 1.5, 1.5];
            ws.max_reach_m = Some(1.5);
            ws.keepout_boxes.clear();
        }
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_low = [0.0f32, -0.20, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_end = [0.0f32, -0.50, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_lead_est = [0.0f32, -0.505, 1.4, 0.0, 0.0, 0.0, 0.0];
        let i_end = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_end).unwrap();
        let i_lead = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_lead_est).unwrap();
        assert!(i_lead > i_end + 0.002);
        // Set cap strictly above `q_end` (so nominal jog admission and nominal steps pass) and
        // strictly below `q_lead_est` (so position-lead overshoot triggers the tracking gate).
        cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - 0.5 * (i_end + i_lead);
        let budget = cfg.power_budget.clone().unwrap();
        let cap = budget.static_admission_cap_a().unwrap();
        assert!(
            predict_static_holding_current_a(&budget, &arm, &q_end).unwrap() < cap
                && predict_static_holding_current_a(&budget, &arm, &q_lead_est).unwrap() > cap
        );

        let mut joints = vec![JointTrackingJoint::default(); cfg.arm_dof()];
        joints[1] = JointTrackingJoint {
            strategy: TrackingStrategy::PositionLead,
            lag_s: 0.10,
            max_lead_rad: 0.03,
            ..Default::default()
        };
        cfg.joint_tracking = Some(JointTrackingConfig { enabled: true, joints });

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_low);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        sup.register_ws_connection(1).await.unwrap();
        let motion_cfg = {
            let inner = sup.inner().read().await;
            Arc::new(MotionConfigSnapshot::from_supervisor(&inner))
        };
        let period_ns = 20_000_000u64;
        let handle = sup
            .start_executor_with_hooks(
                alloc_cfg(Duration::from_nanos(period_ns)),
                PersistTestHooks {
                    clock: Some(clock.clone()),
                    ..Default::default()
                },
            )
            .await
            .unwrap();

        // Warm up and enable torque cleanly so `tracking` is seeded at `q_low`.
        clock.run_steps(period_ns, 2);
        wait_until(Duration::from_secs(2), || sup.hub().latest().is_some()).await;
        let s0 = sup.hub().latest().unwrap();
        let auth_en = Authority {
            lease_generation: 0,
            epoch: s0.obs.epoch_id,
            stop_generation: handle.stop_requests().current(),
            config_revision: 0,
            parent_generation: 0,
        };
        let req_en = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(1),
                1,
                auth_en,
                clock.now() + Duration::from_secs(5),
                Submit::Transition(TransitionOp::TorqueOn),
            )
            .unwrap();
        for _ in 0..20 {
            clock.run_steps(period_ns, 1);
            let rs = drain_broker(&handle);
            if rs.iter().any(|r| {
                matches!(r, Reply::Terminal { request, outcome: Outcome::Completed, .. } if *request == req_en)
            }) {
                break;
            }
        }
        assert!(sup.hub().latest().unwrap().obs.is_torqued);

        let snap = sup.hub().latest().unwrap();
        let msnap = MotionPlanSnapshot::from_published(&snap, Arc::clone(&motion_cfg)).unwrap();
        let prepared = prepare_motion(
            &msnap,
            &MotionRequest::jog(q_end.to_vec(), Some(1.0), None),
        )
        .unwrap();
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((aborted, max_nom_a, saw_lead_frame), delta) =
            gate.run_phase("power_static_load_tracking_planned_abort", || {
                let s_now = sup.hub().latest().unwrap();
                let auth = Authority {
                    lease_generation: 0,
                    epoch: s_now.obs.epoch_id,
                    stop_generation: handle.stop_requests().current(),
                    config_revision: 0,
                    parent_generation: 0,
                };
                let req = handle
                    .broker()
                    .lock()
                    .unwrap()
                    .submit(
                        ClientId(1),
                        2,
                        auth,
                        clock.now() + Duration::from_secs(5),
                        Submit::Install(&|s: &mut PlanSlot| stage_jog(s, &prepared.slot)),
                    )
                    .unwrap();
                let mut aborted = false;
                let mut max_nom_a = 0.0f32;
                let mut saw_lead_frame = false;
                for _ in 0..80 {
                    clock.run_steps(period_ns, 1);
                    let frames_now = wire_log.frames();
                    if let Some(s) = sup.hub().latest() {
                        if let Ok(a) = predict_static_holding_current_a(&budget, &arm, &s.rt.commanded_positions) {
                            max_nom_a = max_nom_a.max(a);
                        }
                        if let Some(last_wire) = frames_now.last() {
                            if last_wire[1] < s.rt.commanded_positions[1] - 1e-4 {
                                saw_lead_frame = true;
                            }
                        }
                        if s.obs.motion_limit.as_ref().map(|m| m.reason)
                            == Some(MotionLimitReason::Power)
                            && s.obs.action.as_ref().is_some_and(|a| {
                                a.state == "failed"
                                    && a.code.as_deref() == Some("STATIC_LOAD_LIMIT")
                            })
                        {
                            aborted = true;
                            break;
                        }
                    }
                    let rs = drain_broker(&handle);
                    if rs.iter().any(|r| {
                        matches!(r, Reply::Terminal { request, outcome: Outcome::Failed("STATIC_LOAD_LIMIT"), .. } if *request == req)
                    }) {
                        aborted = true;
                        break;
                    }
                }
                ((aborted, max_nom_a, saw_lead_frame), aborted && saw_lead_frame)
            });
        assert!(
            delta.is_clean(),
            "planned-motion tracking static-load abort must be zero-alloc/zero-lock: {delta:?}"
        );
        assert!(aborted, "expected planned jog to fail with STATIC_LOAD_LIMIT");
        assert!(saw_lead_frame, "Part B must exercise active PositionLead before refusal");
        assert!(
            max_nom_a < cap,
            "Part B nominal trajectory must remain strictly below cap ({max_nom_a:.4} A < {cap:.4} A) so only tracking lead trips the static-load gate"
        );
        let frames = wire_log.frames();
        assert!(!frames.is_empty(), "Part B must record wire frames including the refusal release");
        for (idx, frame) in frames.iter().enumerate() {
            let a = predict_static_holding_current_a(&budget, &arm, frame).unwrap();
            assert!(
                a <= cap + STATIC_LOAD_EPS_A,
                "Part B wire frame #{idx} exceeded static cap: {a:.4} A > {cap:.4} A (q={frame:?})"
            );
        }

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part C: Tracking rejection fallback braking step static-load refusal
    // (`apply_tracking_fallback_step_into` in `src/supervisor/streams.rs`) recycles `ramp` into
    // `spare_fallback_ramp` and restores `fallback_prev_confirmed` (distinct from initial
    // `commanded_positions`) with zero allocs/deallocs/locks, verified directly on wire writes.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        if let Some(ws) = cfg.workspace.as_mut() {
            ws.floor_z_m = -1.5;
            ws.box_min_m = [-1.5, -1.5, -1.5];
            ws.box_max_m = [1.5, 1.5, 1.5];
            ws.max_reach_m = Some(1.5);
            ws.keepout_boxes.clear();
        }
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_start = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_cmd_distinct = [0.0f32, -0.39, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_hold = [0.0f32, -0.75, 1.4, 0.0, 0.0, 0.0, 0.0];
        let v_start = [0.0f32, -0.50, 0.0, 0.0, 0.0, 0.0, 0.0];
        let i_start = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_start).unwrap();
        let i_hold = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_hold).unwrap();
        assert!(i_hold > i_start + 0.3);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - i_start - 0.002;
        let budget = cfg.power_budget.clone().unwrap();
        let cap = budget.static_admission_cap_a().unwrap();
        assert!(
            predict_static_holding_current_a(&budget, &arm, &q_start).unwrap() < cap
                && predict_static_holding_current_a(&budget, &arm, &q_hold).unwrap() > cap
        );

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

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_start);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let setup = PostReadySetup::new(move |inner, _| {
            // Seed `commanded_positions` DISTINCT from `last_issued_positions` (`q_start`) so
            // asserting restoration to `q_start` proves `fallback_prev_confirmed` restore ran.
            inner.commanded_positions = q_cmd_distinct.to_vec();
            inner.target_positions = q_cmd_distinct.to_vec();
            inner.measured_positions = q_start.to_vec();
            inner.commanded_velocities = v_start.to_vec();
            inner.tracking.record_issued_in_place(&q_start, &v_start, None, None);
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.tracking.fallback_ramp = Some(inner.tracking.build_fallback_ramp(&q_hold, false, &cfg.limits));
            inner.prewarm_rt_buffers();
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
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((saw_power_limit, cmd_q, safety_state), delta) =
            gate.run_phase("power_static_load_tracking_fallback_braking", || {
                let mut saw_power_limit = false;
                for _ in 0..5 {
                    clock.run_steps(period_ns, 1);
                    if let Some(s) = sup.hub().latest() {
                        if s.obs.motion_limit.as_ref().map(|m| m.reason)
                            == Some(MotionLimitReason::Power)
                        {
                            saw_power_limit = true;
                        }
                    }
                }
                let s = sup.hub().latest().unwrap();
                let cmd_q = s.rt.commanded_positions.clone();
                let safety_state = s.obs.safety_state.clone();
                ((saw_power_limit, cmd_q, safety_state), saw_power_limit)
            });
        assert!(
            delta.is_clean(),
            "tracking fallback static-load refusal must be zero-alloc/zero-lock: {delta:?}"
        );
        assert!(saw_power_limit, "expected MotionLimitReason::Power on fallback static-load refusal");
        assert!(
            !matches!(safety_state, armd::safety::SafetyState::Fault(_)),
            "fallback static-load refusal must hold without faulting, got {safety_state:?}"
        );
        assert!(
            (cmd_q[1] - q_start[1]).abs() < 1e-4,
            "fallback static-load refusal must restore commanded J2 from {:.4} to fallback_prev_confirmed ({:.4}), got {:.4}",
            q_cmd_distinct[1],
            q_start[1],
            cmd_q[1]
        );
        let frames = wire_log.frames();
        assert!(!frames.is_empty(), "Part C must record wire frames on refusal");
        for (idx, frame) in frames.iter().enumerate() {
            assert!(
                (frame[1] - q_start[1]).abs() < 1e-4,
                "Part C wire frame #{idx} must hold fallback_prev_confirmed J2 ({:.4}), got {:.4}",
                q_start[1],
                frame[1]
            );
            let a = predict_static_holding_current_a(&budget, &arm, frame).unwrap();
            assert!(
                a <= cap + STATIC_LOAD_EPS_A,
                "Part C wire frame #{idx} exceeded static cap: {a:.4} A > {cap:.4} A"
            );
        }

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part D: Completing-release static-load refusal (`StepStatus::Done` -> `deferred_done`
    // captured while `active_trajectory` is already retired): tracking output exceeds cap on the
    // final release; action MUST fail with `STATIC_LOAD_LIMIT` (never report `completed`) with
    // zero allocs/deallocs/locks and every wire frame within cap.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        if let Some(ws) = cfg.workspace.as_mut() {
            ws.floor_z_m = -1.5;
            ws.box_min_m = [-1.5, -1.5, -1.5];
            ws.box_max_m = [1.5, 1.5, 1.5];
            ws.max_reach_m = Some(1.5);
            ws.keepout_boxes.clear();
        }
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_low = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_prev_issued = [0.0f32, -0.355, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_end = [0.0f32, -0.358, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_lead_est = [0.0f32, -0.365, 1.4, 0.0, 0.0, 0.0, 0.0];
        let v_nom_in_flight = [0.0f32, -0.40, 0.0, 0.0, 0.0, 0.0, 0.0];
        let v_issued_in_flight = [0.0f32, -0.80, 0.0, 0.0, 0.0, 0.0, 0.0];
        let i_end = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_end).unwrap();
        let i_lead = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_lead_est).unwrap();
        assert!(i_lead > i_end + 0.005);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - 0.5 * (i_end + i_lead);
        let budget = cfg.power_budget.clone().unwrap();
        let cap = budget.static_admission_cap_a().unwrap();
        assert!(
            predict_static_holding_current_a(&budget, &arm, &q_end).unwrap() < cap
                && predict_static_holding_current_a(&budget, &arm, &q_lead_est).unwrap() > cap
        );

        let mut joints = vec![JointTrackingJoint::default(); cfg.arm_dof()];
        joints[1] = JointTrackingJoint {
            strategy: TrackingStrategy::PositionLead,
            lag_s: 0.08,
            max_lead_rad: 0.03,
            ..Default::default()
        };
        cfg.joint_tracking = Some(JointTrackingConfig { enabled: true, joints });

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_prev_issued);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let act_id = 42u64;
        let setup = PostReadySetup::new(move |inner, _| {
            inner.measured_positions = q_prev_issued.to_vec();
            inner.commanded_positions = q_low.to_vec();
            inner.target_positions = q_low.to_vec();
            inner.commanded_velocities = v_nom_in_flight.to_vec();
            // Seed tracking mid-flight with active lead velocity `v_issued_in_flight` so even on
            // the completing tick (`StepStatus::Done` -> `commanded_velocities = 0`, `deferred_done
            // = Some(Action(42))`), the acceleration-bounded tracking step overshoots past `cap`.
            inner.tracking.record_issued_in_place(&q_prev_issued, &v_issued_in_flight, None, None);
            inner.tracking.last_nominal = Some((q_low.to_vec(), v_nom_in_flight.to_vec()));
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.last_action = Some(
                serde_json::from_value(serde_json::json!({
                    "id": act_id,
                    "kind": "joint_move",
                    "state": "running",
                    "progress": 0.0,
                    "started_at": 0.0,
                }))
                .expect("valid ActionStatus"),
            );
            // Single-tick duration (0.02s == 1 period): release 1 hits `StepStatus::Done`,
            // retiring `active_trajectory` and setting `deferred_done = Some(Action(42))` BEFORE
            // tracking output evaluation runs.
            let path = armd::motion::JointPath {
                dof: 7,
                arm_dof: 6,
                duration: 0.02,
                s: vec![0.0, 1.0],
                q: vec![q_low, q_end],
                power_scale: 1.0,
            };
            inner.active_trajectory = Some(armd::motion::ActiveTrajectory::new(
                Some(act_id),
                armd::motion::Reference::Path(armd::motion::PathTrajectory::new(path)),
            ));
            inner.prewarm_rt_buffers();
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
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((action_state, action_code, saw_power_limit), delta) =
            gate.run_phase("power_static_load_tracking_completing_release_deferred_done", || {
                let mut saw_power_limit = false;
                for _ in 0..4 {
                    clock.run_steps(period_ns, 1);
                    if let Some(s) = sup.hub().latest() {
                        if s.obs.motion_limit.as_ref().map(|m| m.reason)
                            == Some(MotionLimitReason::Power)
                        {
                            saw_power_limit = true;
                        }
                    }
                }
                let s = sup.hub().latest().unwrap();
                let (st, code) = s
                    .obs
                    .action
                    .as_ref()
                    .filter(|a| a.id == act_id)
                    .map(|a| (a.state, a.code))
                    .unwrap_or_default();
                let failed = st == "failed" && code.as_deref() == Some("STATIC_LOAD_LIMIT");
                ((st, code, saw_power_limit), failed && saw_power_limit)
            });
        assert!(
            delta.is_clean(),
            "completing-release tracking static-load refusal must be zero-alloc/zero-lock: {delta:?}"
        );
        assert_eq!(action_state, "failed", "completing release refused by static load must NEVER complete");
        assert_eq!(action_code.as_deref(), Some("STATIC_LOAD_LIMIT"));
        assert!(saw_power_limit);
        let frames = wire_log.frames();
        assert!(!frames.is_empty(), "Part D must record wire frames");
        for (idx, frame) in frames.iter().enumerate() {
            let a = predict_static_holding_current_a(&budget, &arm, frame).unwrap();
            assert!(
                a <= cap + STATIC_LOAD_EPS_A,
                "Part D wire frame #{idx} exceeded static cap: {a:.4} A > {cap:.4} A"
            );
        }

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part E: Position-lead candidate 0 rejected by `sweep_linear_step_slotbuf_rt` while
    // candidate 1 (`m = 0.0`, withdrawn) passes — uses a 2-tick `JointPath` whose tick 1 is at
    // peak velocity (u = 0.5, NOT decelerating, `desired_lead = +0.030 rad`), proving zero lead
    // (`|wire - cmd| < 1e-4`) came strictly from candidate-0 wall rejection + withdrawal with
    // zero RT heap allocations/deallocations.
    {
        use armd::model::WorkspacePolicy;

        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        cfg.camera_mount.offset_m = None;
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        let a_max_j0 = cfg.limits[0].max_acceleration;
        let dt_f32 = 0.02f32;
        // Choose `d = q_end - q_start` small enough that on tick 1 (`u = 0.5`, `q_mid = q_start + d/2`,
        // peak velocity), the acceleration-bounded lead candidate (`q_mid + a_max * dt^2`)
        // strictly exceeds `q_end` while `q_end` stays safely inside the workspace wall.
        let d = (a_max_j0 * dt_f32 * dt_f32 * 0.8).min(0.004);
        let q_start = [0.150f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q_mid = [0.150 + 0.5 * d, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q_end = [0.150 + d, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let cand0_j0 = q_mid[0] + a_max_j0 * dt_f32 * dt_f32;
        assert!(cand0_j0 > q_end[0] + 2e-4, "cand0 ({cand0_j0:.5}) must overshoot q_end ({:.5})", q_end[0]);
        let q_wall = [0.5 * (q_end[0] + cand0_j0), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let v_seed = [0.5 * d / dt_f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let p_end = cfg.arm_model.frames_f32(&q_end).unwrap().end.p;
        let p_wall = cfg.arm_model.frames_f32(&q_wall).unwrap().end.p;
        let mut box_min = [-1.5f32, -1.5, -1.5];
        let mut box_max = [1.5f32, 1.5, 1.5];
        if p_wall[1] > p_end[1] {
            box_max[1] = p_wall[1] as f32;
        } else {
            box_min[1] = p_wall[1] as f32;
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
                    lag_s: 0.10,
                    max_lead_rad: 0.03,
                    ..Default::default()
                })
                .collect(),
        });

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_start);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let setup = PostReadySetup::new(move |inner, _| {
            inner.measured_positions = q_start.to_vec();
            inner.commanded_positions = q_start.to_vec();
            inner.target_positions = q_start.to_vec();
            inner.commanded_velocities = v_seed.to_vec();
            inner.tracking.record_issued_in_place(&q_start, &v_seed, None, None);
            inner.tracking.last_nominal = Some((q_start.to_vec(), v_seed.to_vec()));
            inner.tracking.history_state = TrackingHistoryState::Issued;
            let path = armd::motion::JointPath {
                dof: 7,
                arm_dof: 6,
                duration: 0.04,
                s: vec![0.0, 1.0],
                q: vec![q_start, q_end],
                power_scale: 1.0,
            };
            inner.active_trajectory = Some(armd::motion::ActiveTrajectory::new(
                None,
                armd::motion::Reference::Path(armd::motion::PathTrajectory::new(path)),
            ));
            inner.prewarm_rt_buffers();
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
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((tick1_cmd, tick1_wire, reached_end), delta) =
            gate.run_phase("tracking_candidate0_ws_reject_withdraw_zero_alloc", || {
                // Release 1: midpoint u = 0.5 (`cmd_j0 == q_mid[0]`, peak velocity, candidate 0
                // hits wall at `q_wall[0]` -> candidate 1 withdraws to `q_mid[0]`).
                clock.run_steps(period_ns, 1);
                let s1 = sup.hub().latest().unwrap();
                let mut tick1_cmd = [0.0f32; 7];
                tick1_cmd.copy_from_slice(&s1.rt.commanded_positions[..7]);
                let tick1_wire = wire_log.frames()[0];
                // Finish the path cleanly on subsequent releases.
                clock.run_steps(period_ns, 3);
                let s_end = sup.hub().latest().unwrap();
                let withdrew_on_tick1 = (tick1_cmd[0] - q_mid[0]).abs() < 1e-4
                    && (tick1_wire[0] - tick1_cmd[0]).abs() < 1e-4;
                let reached = (s_end.rt.commanded_positions[0] - q_end[0]).abs() < 1e-4
                    && !matches!(s_end.obs.safety_state, armd::safety::SafetyState::Fault(_));
                ((tick1_cmd, tick1_wire, reached), withdrew_on_tick1 && reached)
            });
        assert!(
            delta.is_clean(),
            "candidate-0 workspace rejection falling back to withdrawal must be zero-alloc/zero-lock: {delta:?}"
        );
        assert!(reached_end, "Part E 2-tick path must complete without faulting");
        // Independently prove via `WorkspaceEvaluator` that candidate 0 (`cand0_j0`) violated
        // the box wall on tick 1 while withdrawn candidate 1 (`tick1_wire`) passed.
        let eval = armd::chain::WorkspaceEvaluator::new(
            &cfg.arm_model,
            cfg.workspace.as_ref().unwrap(),
            &cfg.camera_mount,
        );
        let mut c_prev = eval.alloc_buf();
        eval.eval_into_slotbuf_rt(&q_start, &mut c_prev, "verify").unwrap();
        let mut min_d_cand0 = eval.init_min_depths(&c_prev);
        let mut stack = Box::new(armd::chain::RtSweepStack::default());
        let mut cand0 = tick1_cmd;
        cand0[0] = cand0_j0;
        let mut b0 = armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK;
        assert!(
            eval.sweep_linear_step_slotbuf_rt(
                &q_start,
                &cand0,
                &c_prev,
                &mut min_d_cand0,
                &mut b0,
                armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK,
                "verify",
                "verify",
                &mut stack,
            )
            .is_err(),
            "candidate 0 ({cand0:?}) on tick 1 must violate the workspace wall"
        );
        let mut min_d_cand1 = eval.init_min_depths(&c_prev);
        let mut b1 = armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK;
        eval.sweep_linear_step_slotbuf_rt(
            &q_start,
            &tick1_wire,
            &c_prev,
            &mut min_d_cand1,
            &mut b1,
            armd::supervisor::MAX_KEEPOUT_EVALS_PER_TICK,
            "verify",
            "verify",
            &mut stack,
        )
        .expect("withdrawn candidate 1 emitted on tick 1 must pass the workspace sweep");

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part F (R2 Blocker regression): Immediate tracking workspace rejection where
    // `issued current < cap < fallback candidate current <= measured current` and
    // `static_ceiling_a == None`. The rejection handler invalidates `tracking.last_issued_positions`
    // and replaces `commanded_positions` with `measured_positions` BEFORE
    // `apply_tracking_fallback_step_into` runs; admission MUST compare against captured
    // `fallback_prev_confirmed` (`q_issued`), refuse the over-cap fallback step, and emit
    // `q_issued` on the wire with zero allocs/deallocs/locks.
    {
        use armd::model::WorkspacePolicy;

        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        cfg.camera_mount.offset_m = None;
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_issued = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_measured = [0.0f32, -0.55, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_cmd_wall = [0.25f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let v_issued = [0.0f32, -0.50, 0.0, 0.0, 0.0, 0.0, 0.0];
        let i_issued = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_issued).unwrap();
        let i_meas = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_measured).unwrap();
        assert!(i_meas > i_issued + 0.10);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - i_issued - 0.002;
        let budget = cfg.power_budget.clone().unwrap();
        let cap = budget.static_admission_cap_a().unwrap();
        assert!(
            predict_static_holding_current_a(&budget, &arm, &q_issued).unwrap() < cap
                && predict_static_holding_current_a(&budget, &arm, &q_measured).unwrap() > cap
        );

        // Place a box wall along Y between `J1 = 0.0` (`q_issued`/`q_measured`, inside box) and
        // `J1 = 0.25` (`q_cmd_wall`, outside box) so `compute_position_lead_output_into` fails
        // immediately with `WorkspaceRt`, while `tracking_fallback_compute_into` (at `J1 = 0.0`,
        // braking from `q_issued` toward `q_measured`) stays inside the box and produces an
        // `Ok(fb)` step whose static load lies in `(cap, i_meas]`.
        let p_in = arm.frames_f32(&q_issued).unwrap().end.p;
        let p_out = arm.frames_f32(&q_cmd_wall).unwrap().end.p;
        let mut box_min = [-1.5f32, -1.5, -1.5];
        let mut box_max = [1.5f32, 1.5, 1.5];
        if p_out[1] > p_in[1] {
            box_max[1] = (0.5 * (p_in[1] + p_out[1])) as f32;
        } else {
            box_min[1] = (0.5 * (p_in[1] + p_out[1])) as f32;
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

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_measured);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let setup = PostReadySetup::new(move |inner, _| {
            inner.measured_positions = q_measured.to_vec();
            inner.commanded_positions = q_cmd_wall.to_vec();
            inner.target_positions = q_cmd_wall.to_vec();
            inner.commanded_velocities = vec![0.0; 7];
            inner.tracking.record_issued_in_place(&q_issued, &v_issued, None, None);
            inner.tracking.last_nominal = Some((q_cmd_wall.to_vec(), vec![0.0; 7]));
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.servo_stream_active = true;
            inner.prewarm_rt_buffers();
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
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((saw_power_limit, cmd_q), delta) =
            gate.run_phase("immediate_tracking_reject_fallback_static_load_refusal", || {
                let mut saw_power_limit = false;
                for _ in 0..3 {
                    clock.run_steps(period_ns, 1);
                    if let Some(s) = sup.hub().latest() {
                        if s.obs.motion_limit.as_ref().map(|m| m.reason)
                            == Some(MotionLimitReason::Power)
                        {
                            saw_power_limit = true;
                        }
                    }
                }
                let cmd_q = sup.hub().latest().unwrap().rt.commanded_positions.clone();
                ((saw_power_limit, cmd_q), saw_power_limit)
            });
        assert!(
            delta.is_clean(),
            "immediate tracking rejection fallback static-load refusal must be zero-alloc/zero-lock: {delta:?}"
        );
        assert!(saw_power_limit, "expected MotionLimitReason::Power when fallback step exceeds cap relative to fallback_prev_confirmed");
        assert!(
            (cmd_q[1] - q_issued[1]).abs() < 1e-4,
            "Part F must hold fallback_prev_confirmed J2 ({:.4}), not measured ({:.4}), got {:.4}",
            q_issued[1],
            q_measured[1],
            cmd_q[1]
        );
        let frames = wire_log.frames();
        assert!(!frames.is_empty(), "Part F must record wire frames");
        for (idx, frame) in frames.iter().enumerate() {
            let a = predict_static_holding_current_a(&budget, &arm, frame).unwrap();
            assert!(
                a <= cap + STATIC_LOAD_EPS_A,
                "Part F wire frame #{idx} exceeded static cap: {a:.4} A > {cap:.4} A (q={frame:?})"
            );
            assert!(
                (frame[1] - q_issued[1]).abs() < 1e-4,
                "Part F wire frame #{idx} must hold q_issued J2 ({:.4}), got {:.4}",
                q_issued[1],
                frame[1]
            );
        }

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }

    // Part G (R2 Major 1 regression): Final quintic release (`Stepped::Quintic(finished=true)` ->
    // `active_trajectory = None`, `quintic_settle = Some((act_id, Settle))`) where tracking output
    // exceeds static cap. The settling action MUST fail with `STATIC_LOAD_LIMIT` and never report
    // `done` on subsequent accepted releases, with zero allocs/deallocs/locks.
    {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.control_frequency_hz = 50;
        if let Some(ws) = cfg.workspace.as_mut() {
            ws.floor_z_m = -1.5;
            ws.box_min_m = [-1.5, -1.5, -1.5];
            ws.box_max_m = [1.5, 1.5, 1.5];
            ws.max_reach_m = Some(1.5);
            ws.keepout_boxes.clear();
        }
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_low = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_prev_issued = [0.0f32, -0.355, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_end = [0.0f32, -0.358, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_lead_est = [0.0f32, -0.365, 1.4, 0.0, 0.0, 0.0, 0.0];
        let v_nom_in_flight = [0.0f32, -0.40, 0.0, 0.0, 0.0, 0.0, 0.0];
        let v_issued_in_flight = [0.0f32, -0.80, 0.0, 0.0, 0.0, 0.0, 0.0];
        let i_end = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_end).unwrap();
        let i_lead = predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_lead_est).unwrap();
        cfg.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - 0.5 * (i_end + i_lead);
        let budget = cfg.power_budget.clone().unwrap();
        let cap = budget.static_admission_cap_a().unwrap();
        assert!(
            predict_static_holding_current_a(&budget, &arm, &q_end).unwrap() < cap
                && predict_static_holding_current_a(&budget, &arm, &q_lead_est).unwrap() > cap
        );

        let mut joints = vec![JointTrackingJoint::default(); cfg.arm_dof()];
        joints[1] = JointTrackingJoint {
            strategy: TrackingStrategy::PositionLead,
            lag_s: 0.08,
            max_lead_rad: 0.03,
            ..Default::default()
        };
        cfg.joint_tracking = Some(JointTrackingConfig { enabled: true, joints });

        let clock = ScriptedClock::new();
        let wire_log = WireWriteLog::new();
        let (mut drv, _fail) = WakeDriver::new(7, Duration::from_millis(2), Some(clock.clone()));
        drv.q[..7].copy_from_slice(&q_prev_issued);
        let drv = drv.with_wire_log(Arc::clone(&wire_log));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
        sup.set_lease_enabled(false).await;
        let act_id = 43u64;
        let setup = PostReadySetup::new(move |inner, _| {
            inner.measured_positions = q_prev_issued.to_vec();
            inner.commanded_positions = q_low.to_vec();
            inner.target_positions = q_low.to_vec();
            inner.commanded_velocities = v_nom_in_flight.to_vec();
            inner.tracking.record_issued_in_place(&q_prev_issued, &v_issued_in_flight, None, None);
            inner.tracking.last_nominal = Some((q_low.to_vec(), v_nom_in_flight.to_vec()));
            inner.tracking.history_state = TrackingHistoryState::Issued;
            inner.last_action = Some(
                serde_json::from_value(serde_json::json!({
                    "id": act_id,
                    "kind": "joint_move",
                    "state": "running",
                    "progress": 0.0,
                    "started_at": 0.0,
                }))
                .expect("valid ActionStatus"),
            );
            let traj = armd::trajectory::MultiJointQuinticTrajectory::new(
                &q_low,
                &v_nom_in_flight,
                &q_end,
                &[0.0; 7],
                0.02,
            )
            .unwrap();
            inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, Some(act_id)));
            inner.prewarm_rt_buffers();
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
        wire_log.reset();

        let gate = RtReleaseGate::new(&sup, &handle);
        let ((action_state, action_code, saw_power_limit), delta) =
            gate.run_phase("power_static_load_tracking_final_quintic_settle_refusal", || {
                let mut saw_power_limit = false;
                for _ in 0..10 {
                    clock.run_steps(period_ns, 1);
                    if let Some(s) = sup.hub().latest() {
                        if s.obs.motion_limit.as_ref().map(|m| m.reason)
                            == Some(MotionLimitReason::Power)
                        {
                            saw_power_limit = true;
                        }
                    }
                }
                let s = sup.hub().latest().unwrap();
                let (st, code) = s
                    .obs
                    .action
                    .as_ref()
                    .filter(|a| a.id == act_id)
                    .map(|a| (a.state, a.code))
                    .unwrap_or_default();
                let failed = st == "failed" && code.as_deref() == Some("STATIC_LOAD_LIMIT");
                ((st, code, saw_power_limit), failed && saw_power_limit)
            });
        assert!(
            delta.is_clean(),
            "final quintic settle tracking static-load refusal must be zero-alloc/zero-lock: {delta:?}"
        );
        assert_eq!(action_state, "failed", "final quintic release refused by static load must NEVER settle to done");
        assert_eq!(action_code.as_deref(), Some("STATIC_LOAD_LIMIT"));
        assert!(saw_power_limit);
        let frames = wire_log.frames();
        assert!(!frames.is_empty(), "Part G must record wire frames");
        for (idx, frame) in frames.iter().enumerate() {
            let a = predict_static_holding_current_a(&budget, &arm, frame).unwrap();
            assert!(
                a <= cap + STATIC_LOAD_EPS_A,
                "Part G wire frame #{idx} exceeded static cap: {a:.4} A > {cap:.4} A"
            );
        }

        tokio::task::spawn_blocking(move || handle.stop_and_join())
            .await
            .unwrap();
    }
}
