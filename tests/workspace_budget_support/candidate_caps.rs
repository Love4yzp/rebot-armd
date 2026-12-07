use super::{base_cfg, count_release_heap, OffsetFollowDriver};
use crate::common::{sim_at, INSPECT};
use armd::chain::{
    EvalBufs, ReturnWitnessKind, RtCertBudget, WorkspaceEvaluator, WorkspaceFailureKindRt,
};
use armd::diagnostics::alloc::AllocCounts;
use armd::model::KeepoutBox;
use armd::rt_core::broker::{Capacities, ClientId, Submit};
use armd::rt_core::ops::{CoreOps, ReleaseFixture};
use armd::rt_core::requests::motion::{
    install_jog_at, prepare_motion, stage_jog, MotionInstallError, MotionPlanSnapshot,
    MotionRequest,
};
use armd::safety::FaultCode;
use armd::tracking::{JointTrackingConfig, TrackingStrategy};
use std::time::{Duration, Instant};

pub(super) fn subdivided_bridge_fixture() -> (armd::model::ArmConfig, [f32; 7], [f32; 7], [f32; 7])
{
    let mut cfg = base_cfg();
    let mut start = INSPECT;
    start[0] = 0.009;
    let mut measured = start;
    measured[0] = -0.009;
    let mut goal = start;
    goal[0] = 0.05;
    // A thin barrier at the quarter point leaves the bridge midpoint and endpoints clear.
    let mut quarter = start;
    quarter[0] = measured[0] + (start[0] - measured[0]) * 0.25;
    let p = cfg.arm_model.fk_f32(&quarter).unwrap().p.map(|v| v as f32);
    cfg.base_check_points_end_m = vec![[0.0; 3]];
    cfg.permanent_tool_check_points_end_m.clear();
    cfg.transient_payload_check_points_end_m.clear();
    cfg.camera_mount = Default::default();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.floor_z_m = -2.0;
    ws.box_min_m = [-2.0; 3];
    ws.box_max_m = [2.0; 3];
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = cfg.base_check_points_end_m.clone();
    ws.keepout_boxes = vec![KeepoutBox {
        name: "bridge_quarter".into(),
        min_m: [p[0] - 0.01, p[1] - 0.0005, p[2] - 0.01],
        max_m: [p[0] + 0.01, p[1] + 0.0005, p[2] + 0.01],
    }];

    (cfg, start, measured, goal)
}

#[test]
fn t1_bridge_needing_subdivision_is_stale_until_feedback_converges_and_a_fresh_plan_installs() {
    let (cfg, start, measured, goal) = subdivided_bridge_fixture();
    let ws = cfg.workspace.as_ref().unwrap();
    // Establish independently that the full linear cell is unresolved and the walk reaches cell two.
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
    let eval = WorkspaceEvaluator::new_with_tcp_in(
        &cfg.arm_model,
        ws,
        &cfg.camera_mount,
        cfg.tcp_offset,
        &mut bufs,
    );
    let mut clearance = eval.alloc_buf();
    eval.eval_into(&measured, &mut clearance, "bridge_fixture")
        .unwrap();
    let mut depths = eval.init_min_depths(&clearance);
    let mut proof_budget = RtCertBudget::for_cells(2, eval.total_slots, cfg.arm_model.arm_dof());
    let result = eval.certify_linear_step_rt(
        &measured,
        &start,
        0,
        clearance.as_slice(),
        depths.as_mut_slice(),
        &mut proof_budget,
        "bridge_fixture",
        &mut bufs,
    );
    assert!(
        matches!(result, Err(err) if matches!(err.kind,
        WorkspaceFailureKindRt::ReturnCertificate { witness, .. }
            if witness.kind == ReturnWitnessKind::ReturnUnverified)),
        "bridge fixture: {result:?}"
    );
    assert_eq!(
        proof_budget.cells_used, 2,
        "bridge fixture must reach a second cell"
    );
    eval.recycle(&mut bufs);

    let mut owner = sim_at(cfg, &start);
    owner.rt_executor_owned = true;
    owner.prewarm_rt_buffers();
    let snapshot = MotionPlanSnapshot::from_supervisor(&owner);
    let request = MotionRequest::jog(goal.to_vec(), Some(0.4), None);
    let plan = prepare_motion(&snapshot, &request).expect("certify commanded trajectory");
    owner.measured_positions.copy_from_slice(&measured);
    let boot = owner.boot_id();
    for _ in 0..2 {
        let (refused, heap) = count_release_heap(|| {
            owner.begin_release_cert_budget();
            let stamp = owner.current_admission_stamp();
            let refused = install_jog_at(
                &mut owner,
                stamp,
                &plan.slot,
                None,
                None,
                false,
                boot,
                Instant::now(),
            );
            owner.end_release_cert_budget();
            refused
        });
        assert_eq!(
            heap,
            AllocCounts::ZERO,
            "bridge refusal release heap operations"
        );
        assert!(
            matches!(refused, Err(MotionInstallError::PlanStale)),
            "{refused:?}"
        );
        assert!(owner.active_trajectory.is_none());
        assert_eq!(owner.commanded_positions, start);
        assert_eq!(
            owner.release_cert_cells_used(),
            1,
            "T1 unresolved live bridge charged cells"
        );
        assert_eq!(
            owner.release_raw_cert_cells_used(),
            1,
            "T1 unresolved live bridge evaluated cells"
        );
        assert_eq!(
            owner.release_fk_evals_used(),
            3,
            "T1 unresolved live bridge point FKs"
        );
    }

    owner.measured_positions.copy_from_slice(&start);
    let fresh = MotionPlanSnapshot::from_supervisor(&owner).with_authority(snapshot.authority);
    assert_eq!(fresh.authority.deadline, snapshot.authority.deadline);
    let plan = prepare_motion(&fresh, &request).expect("recertify with converged feedback");
    owner.begin_release_cert_budget();
    let stamp = owner.current_admission_stamp();
    install_jog_at(
        &mut owner,
        stamp,
        &plan.slot,
        plan.heap_traj,
        None,
        false,
        boot,
        Instant::now(),
    )
    .expect("fresh same-pose install");
    owner.end_release_cert_budget();
    assert!(owner.active_trajectory.is_some());
    assert_eq!(
        owner.release_cert_cells_used(),
        0,
        "T1 same-pose install charged cells"
    );
    assert_eq!(
        owner.release_raw_cert_cells_used(),
        0,
        "T1 same-pose install evaluated cells"
    );
    assert_eq!(owner.release_fk_evals_used(), 2, "T1 same-pose install FKs");
}

#[test]
fn t4_owner_release_installs_bridge_then_rejects_lead_and_brakes() {
    let mut cfg = base_cfg();
    let start = INSPECT;
    let mut previous = start;
    previous[0] = -0.025;
    let mut goal = start;
    goal[0] = 0.025;
    let p_prev = cfg.arm_model.fk_f32(&previous).unwrap().p;
    let p_start = cfg.arm_model.fk_f32(&start).unwrap().p;
    let dy = p_start[1] - p_prev[1];
    let y_edges = [p_prev[1] - dy * 0.04, p_prev[1] + dy * 0.8];
    let ws = cfg.workspace.as_mut().unwrap();
    ws.floor_z_m = -2.0;
    ws.box_min_m = [-2.0; 3];
    ws.box_max_m = [2.0; 3];
    ws.max_reach_m = Some(2.0);
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.keepout_boxes = vec![KeepoutBox {
        name: "lead_barrier".into(),
        min_m: [
            (p_prev[0] - 0.05) as f32,
            y_edges[0].min(y_edges[1]) as f32,
            (p_prev[2] - 0.05) as f32,
        ],
        max_m: [
            (p_prev[0] + 0.05) as f32,
            y_edges[0].max(y_edges[1]) as f32,
            (p_prev[2] + 0.05) as f32,
        ],
    }];
    let mut tracking = JointTrackingConfig::rebot_dm();
    tracking.enabled = true;
    for joint in &mut tracking.joints {
        joint.strategy = TrackingStrategy::Position;
    }
    tracking.joints[0].strategy = TrackingStrategy::PositionLead;
    tracking.joints[0].lag_s = 0.01;
    cfg.joint_tracking = Some(tracking);
    cfg.limits[0].max_velocity = 10.0;
    cfg.limits[0].max_acceleration = 200.0;
    cfg.planned_max_velocity = None;
    cfg.speed_cap = None;

    let driver = OffsetFollowDriver::stationary(&start, &[0.0; 7]);
    let feedback = driver.positions.clone();
    let written = driver.written.clone();
    let mut owner = armd::SupervisorInner::new(cfg).with_driver(Box::new(driver));
    owner.lease_enabled = false;
    owner.commanded_positions.copy_from_slice(&start);
    owner.measured_positions.copy_from_slice(&start);
    owner.target_positions.copy_from_slice(&start);
    owner.rt_executor_owned = true;
    owner.safety.set_off_thread_reclaim(true);
    owner.prewarm_rt_buffers();
    owner.tracking.seed(&start);
    let (mut fx, mut broker, _, _) = ReleaseFixture::new_fresh(owner, Capacities::default());
    fx.step();
    let stamp = fx.core.current_admission_stamp();
    let admitted = fx.core.check_admission(stamp).unwrap();
    armd::SupervisorInner::enable_torque(admitted).unwrap();
    // Fill the reusable observation slots before counting the full owner release.
    for _ in 0..4 {
        fx.step();
        assert!(
            fx.core.safety.fault().is_none(),
            "owner warmup: {:?}",
            fx.core.safety.fault()
        );
    }
    fx.core.tracking.seed(&previous);

    let snapshot = MotionPlanSnapshot::from_supervisor(&fx.core);
    let plan = prepare_motion(
        &snapshot,
        &MotionRequest::jog(goal.to_vec(), Some(0.4), None),
    )
    .expect("the nominal jog moves away from the lead barrier");
    let now = fx.now();
    let request = broker
        .submit(
            ClientId(0),
            1,
            fx.core.authority(&fx.ctx(now)),
            snapshot.authority.deadline,
            Submit::Install(&|slot| stage_jog(slot, &plan.slot)),
        )
        .unwrap();
    feedback.lock().unwrap()[0] += 1e-4;
    written.lock().unwrap().clear();

    let clock = fx.clock().clone();
    let (release, heap) = count_release_heap(|| {
        fx.step_with_clock(|| {
            clock.advance(Duration::from_micros(20));
            clock.now()
        })
    });
    assert!(
        matches!(release.command, Some((id, Ok(_))) if id == request),
        "{release:?}"
    );
    assert!(
        fx.core.safety.fault().is_some_and(|f| {
            f.code == FaultCode::Other && f.message.contains("tracking output rejected")
        }),
        "expected lead rejection after installation: {:?}",
        fx.core.safety.fault()
    );
    let frame = written.lock().unwrap();
    assert_eq!(
        frame.len(),
        start.len(),
        "same release must transmit a braking frame"
    );
    assert_eq!(
        frame[0].position, previous[0],
        "braking stays at the last issued pose"
    );
    assert_eq!(frame[0].velocity, Some(0.0));
    assert!(
        fx.core.tracking.holding_fallback_pose,
        "braking reached a confirmed hold"
    );
    assert_eq!(
        fx.core.release_cert_cells_used(),
        1,
        "T4 owner release charged cells"
    );
    assert_eq!(
        fx.core.release_raw_cert_cells_used(),
        1,
        "T4 owner release evaluated cells"
    );
    assert_eq!(
        heap,
        AllocCounts::ZERO,
        "T4 owner release allocations and frees"
    );
    assert_eq!(
        fx.core.tracking.last_tick_sweep_evals, 3,
        "T4 owner release bisections"
    );
    assert_eq!(fx.core.release_fk_evals_used(), 12, "T4 owner release FKs");
}

#[test]
fn t4_preseeded_tracking_release_exact_counts() {
    use super::t4_tracking_case;
    use armd::SupervisorInner;

    for label in ["119x6", "135x6", "183x6", "256x6", "256x8"] {
        let (cfg, q0, p0, _, _) = t4_tracking_case(label);
        let mut q_probe = q0.clone();
        q_probe[1] += 0.02;
        let up_sign = if cfg.arm_model.fk_f32(&q_probe).unwrap().p[2] > p0[2] {
            1.0f32
        } else {
            -1.0f32
        };
        let mut q_up = q0.clone();
        q_up[1] += up_sign * 0.06;
        let drv = OffsetFollowDriver::stationary(&q0, &vec![0.0; q0.len()]);
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.rt_executor_owned = true;
        let s0 = inner.current_admission_stamp();
        inner
            .check_admission(s0)
            .and_then(|a| SupervisorInner::enable_torque(a))
            .unwrap();
        inner.commanded_positions = q0.clone();
        inner.measured_positions = q0.clone();
        inner.target_positions = q0.clone();
        inner.prewarm_rt_buffers();
        inner.tracking.seed(&q0);

        let msnap = MotionPlanSnapshot::from_supervisor(&inner);
        let plan = prepare_motion(&msnap, &MotionRequest::jog(q_up.clone(), Some(0.4), None))
            .expect("T4 off-thread prepare");
        inner.measured_positions[0] += 1e-4; // distinct bridge

        let s1 = inner.current_admission_stamp();
        let boot = inner.boot_id();
        let (installed, heap) = count_release_heap(|| {
            inner.begin_release_cert_budget();
            let installed = install_jog_at(
                &mut inner,
                s1,
                &plan.slot,
                plan.heap_traj,
                None,
                false,
                boot,
                Instant::now(),
            );
            inner.tick_control(0.02);
            inner.end_release_cert_budget();
            installed
        });
        installed.unwrap_or_else(|e| panic!("T4({label}): install_jog_at MUST succeed, got {e:?}"));
        assert_eq!(
            heap,
            AllocCounts::ZERO,
            "T4({label}): release allocations and frees"
        );

        assert_eq!(
            inner.release_cert_cells_used(),
            1,
            "T4({label}): bridge cells"
        );
        assert_eq!(
            inner.release_raw_cert_cells_used(),
            1,
            "T4({label}): evaluated bridge cells"
        );
        // Three bridge points and two pairs of lead endpoints (previous and fresh feedback).
        assert_eq!(
            inner.release_fk_evals_used(),
            7,
            "T4({label}): release point FKs"
        );
        assert_eq!(
            inner.tracking.last_tick_sweep_evals, 0,
            "T4({label}): tracking needs no bisections"
        );
    }
}

#[test]
fn t4_servo_release_exhausts_shared_sweep_without_heap_operations() {
    use armd::rt_core::mailbox::{Submitted, TargetFrame, MAX_DOF};
    use armd::SupervisorInner;

    let start = INSPECT;
    let mut cfg = base_cfg();
    cfg.workspace.as_mut().unwrap().floor_z_m = 5.0;
    cfg.limits[0].max_velocity = 30.0;
    cfg.limits[0].max_acceleration = 500.0;
    cfg.planned_max_velocity = None;
    cfg.speed_cap = None;
    cfg.max_jerk = None;
    cfg.servo_max_velocity = Some(vec![Some(30.0); 7]);
    let mut owner = sim_at(cfg, &start);
    owner.rt_executor_owned = true;
    owner.safety.set_off_thread_reclaim(true);
    owner.lease_enabled = true;
    let lease = owner.acquire_lease("sweep-exhaustion").unwrap();
    let stamp = owner.current_admission_stamp();
    SupervisorInner::authorize_servo_stream(owner.check_admission(stamp).unwrap(), lease).unwrap();
    owner.prewarm_rt_buffers();
    let (mut fx, _broker, mut targets, _) = ReleaseFixture::new_fresh(owner, Capacities::default());
    for _ in 0..4 {
        fx.step();
    }
    let now = fx.now();
    let ctx = fx.ctx(now);
    let mut q = [0.0; MAX_DOF];
    q[..start.len()].copy_from_slice(&start);
    q[0] += 0.1;
    let frame = TargetFrame {
        arm: ctx.arm,
        boot: ctx.boot,
        stream: fx.core.core.target_authority().stream.unwrap(),
        seq: 1,
        authority: fx.core.authority(&ctx),
        policy_generation: 0,
        input_at: now,
        vision_at: None,
        vision_frame_id: None,
        deadline: now + Duration::from_secs(1),
        dof: start.len() as u8,
        q,
        replaceable: true, kin_hash: 0, jog_armed: 0, jog_seq: 0,
    };
    assert_eq!(targets.submit(frame), Submitted::Accepted);
    let (report, heap) = count_release_heap(|| fx.step());
    assert!(matches!(report.target, Some((1, Ok(())))), "{report:?}");
    assert_eq!(fx.core.tracking.last_tick_sweep_evals, 16);
    assert_eq!(fx.core.commanded_positions.as_slice(), &start);
    assert_eq!(fx.core.release_cert_cells_used(), 0);
    assert_eq!(
        fx.core
            .workspace_violation
            .as_ref()
            .unwrap()
            .constraint_id
            .as_deref(),
        Some("sweep_budget")
    );
    assert_eq!(heap, AllocCounts::ZERO);
}
