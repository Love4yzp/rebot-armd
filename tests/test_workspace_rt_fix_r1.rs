mod common;

use std::time::{Duration, Instant};

use armd::kinematics;
use armd::model::{ArmConfig, KeepoutBox};
use armd::motion;
use armd::rt_core::broker::{Capacities, ClientId, Reply, Submit};
use armd::rt_core::ids::ArmId;
use armd::rt_core::ops::{CommitCtx, CoreOps, PlanSlot, Primitive, ReleaseEngine};
use armd::rt_core::requests::actions::{
    prepare_move_to, ActionSnapshot, ActionSubmit, PreparedActionKind, PreparedMoveAction,
    StagedAction, DEFAULT_ACTION_DEADLINE,
};
use armd::SupervisorInner;
use common::INSPECT;
use serde_json::json;

fn base_cfg() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.torque_guard = None;
    cfg.backlash_approach = None;
    cfg.lease_timeout_ms = 60_000;
    cfg
}

fn submit_and_step_slot(
    rt: &mut SupervisorInner,
    kind: PreparedActionKind,
    adm_req_id: u64,
    staged: PlanSlot,
) -> Reply {
    let boot = rt.boot_id();
    let (mut engine, mut broker, _tw, _stops) = ReleaseEngine::new(
        boot,
        Capacities { commands: 8, plans: 4, replies: 16 },
    );
    let now = Instant::now();
    let dl = now + DEFAULT_ACTION_DEADLINE;
    let auth = rt
        .planning_snapshot(&CommitCtx {
            arm: ArmId::LOCAL,
            boot,
            now,
            stop_generation: rt.current_stop_gen(),
        })
        .authority;
    let write_fn = |slot: &mut PlanSlot| {
        *slot = staged.clone();
    };
    let _req = broker
        .submit(
            ClientId(0),
            1,
            auth,
            dl,
            Submit::Action(ActionSubmit::InstallPrepared {
                write: &write_fn,
                kind,
                prepared_boot: boot,
                admission_request_id: adm_req_id,
                check_workspace_revision: true,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: None,
                power_budget_revision: None,
            }),
        )
        .unwrap();
    let _ = engine.step(rt, &mut || now, 0.02, now + Duration::from_millis(20), 1);
    let mut replies = Vec::new();
    broker.poll(|_, r| {
        replies.push(r);
        true
    });
    assert_eq!(replies.len(), 1, "expected 1 reply, got {replies:?}");
    replies.remove(0)
}

/// R1: Off-thread quintic cert MUST widen for RT start/v0 tolerances (`1e-4 rad`, `1e-3 rad/s`),
/// bind `ReturnCertificate` to curve inputs/duration/Cartesian samples, refuse curves whose
/// tolerance envelope touches a keep-out, accept curves clear of the widened envelope and cover
/// live RT rebuilds at max tolerance, and return `PLAN_STALE` on outside-tolerance drift or
/// mutated duration/target/Cartesian samples.
#[test]
fn r1_quintic_widened_cert_covers_max_tolerance_and_rejects_outside_or_mutated() {
    // Move J1 strictly NEGATIVE (`q0[0]=0 -> q_goal[0]=-0.25`) so the nominal curve stays strictly
    // in `y <= y(q0)` for ALL `t in [0, T]`, while a live RT rebuild at max tolerance
    // (`q0' = +9.5e-5 rad`, `v0' = +9.5e-4 rad/s`) overshoots into `y > y(q0)` near `t = 0`!
    let q0 = INSPECT;
    let mut q_goal = q0;
    q_goal[0] -= 0.25;
    let mut cfg_base = base_cfg();
    {
        let ws = cfg_base.workspace.as_mut().unwrap();
        ws.link_capsules.clear();
        ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
        ws.self_collision_enabled = false;
        ws.self_collision_pairs.clear();
        ws.max_reach_m = None;
        cfg_base.camera_mount = armd::model::CameraMount::default();
    }
    let end = cfg_base.arm_model.fk_f32(&q_goal).unwrap();
    let tcp = motion::end_to_tcp(&end, &cfg_base.tcp_offset);
    let quat = kinematics::r_to_quat(&tcp.r);
    let move_joint_body = json!({
        "position": [tcp.p[0], tcp.p[1], tcp.p[2]],
        "orientation": {"quat": [quat[0], quat[1], quat[2], quat[3]]},
        "path": "joint",
        "speed_scale": 0.25
    });

    let rt_probe = common::sim_at(cfg_base.clone(), &q0);
    let adm_p = rt_probe.current_admission_stamp();
    let snap_p = ActionSnapshot::from_inner(&rt_probe, adm_p, Instant::now() + DEFAULT_ACTION_DEADLINE);
    let PreparedMoveAction::Joint(prep_nom) = prepare_move_to(&snap_p, &move_joint_body).unwrap() else {
        panic!("expected Joint");
    };
    let dur = prep_nom.expected_duration_s;
    assert!(dur >= 0.3, "expected non-trivial duration for widening test, got {dur}");
    let nom_traj = armd::trajectory::MultiJointQuinticTrajectory::new(
        &q0,
        &[0.0; 7],
        &q_goal,
        &[0.0; 7],
        dur,
    )
    .unwrap();

    // Rebuilt curve at live RT max tolerance (+9.5e-5 rad, +9.5e-4 rad/s) overshoots into +Y!
    let mut q_tol_start = q0;
    q_tol_start[0] += 9.5e-5;
    let mut v_tol = [0.0f32; 7];
    v_tol[0] = 9.5e-4;
    let rebuilt_max = armd::trajectory::MultiJointQuinticTrajectory::new(
        &q_tol_start,
        &v_tol,
        &q_goal,
        &[0.0; 7],
        dur,
    )
    .unwrap();

    // Find global max Y over entire nominal curve vs entire rebuilt_max curve.
    let global_max_y = |traj: &armd::trajectory::MultiJointQuinticTrajectory| -> (f64, [f32; 7]) {
        let mut best = f64::NEG_INFINITY;
        let mut best_q = q0;
        for step in 0..=400 {
            let t = dur * (step as f64) / 400.0;
            let q = traj.sample(t).positions;
            let y = cfg_base.arm_model.fk_f32(&q).unwrap().p[1];
            if y > best {
                best = y;
                best_q.copy_from_slice(&q[..7]);
            }
        }
        (best, best_q)
    };
    let (y_nom_max, _) = global_max_y(&nom_traj);
    let (y_reb_max, q_reb_peak) = global_max_y(&rebuilt_max);
    let dy = y_reb_max - y_nom_max;
    assert!(
        dy > 2e-5,
        "rebuilt curve at max RT tolerance must overshoot +Y past nominal (dy={dy:.6} m, y_nom_max={y_nom_max:.6}, y_reb_max={y_reb_max:.6})"
    );

    // Place keep-out wall strictly between y_nom_max and y_reb_max (nominal is globally clear,
    // rebuilt_max genuinely intrudes at q_reb_peak!).
    let mut cfg_razor = cfg_base.clone();
    let y_wall = 0.5 * (y_nom_max + y_reb_max);
    let p_peak = cfg_base.arm_model.fk_f32(&q_reb_peak).unwrap().p;
    cfg_razor.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
        name: "r1_razor_ko".into(),
        min_m: [(p_peak[0] - 0.10) as f32, y_wall as f32, (p_peak[2] - 0.10) as f32],
        max_m: [(p_peak[0] + 0.10) as f32, (y_wall + 0.10) as f32, (p_peak[2] + 0.10) as f32],
    });
    {
        let ws_r = cfg_razor.workspace.as_ref().unwrap();
        let v_reb = cfg_razor.arm_model.workspace_violation_with_tcp(&q_reb_peak, ws_r, &cfg_razor.camera_mount, cfg_razor.tcp_offset);
        assert!(v_reb.total > 1e-6, "rebuilt_max peak must intrude razor keepout (got {})", v_reb.total);
    }

    // 1. Off-thread prepare_move_to MUST REFUSE the razor keepout (because widened tolerance envelope intrudes!).
    let mut rt_razor = common::sim_at(cfg_razor.clone(), &q0);
    rt_razor.rt_executor_owned = true;
    let adm_r = rt_razor.current_admission_stamp();
    let snap_r = ActionSnapshot::from_inner(&rt_razor, adm_r, Instant::now() + DEFAULT_ACTION_DEADLINE);
    let res_razor = prepare_move_to(&snap_r, &move_joint_body);
    assert!(
        res_razor.is_err(),
        "R1: off-thread quintic certification MUST refuse a curve whose RT tolerance envelope intrudes a keep-out!"
    );

    // 2. Shift keep-out safely outside the widened envelope (+5 mm beyond y_reb_max):
    //    off-thread prepare MUST accept AND RT install at max tolerance (+9.5e-5 rad, +9.5e-4 rad/s) MUST succeed!
    let mut cfg_safe = cfg_razor.clone();
    cfg_safe.workspace.as_mut().unwrap().keepout_boxes[0].min_m[1] = (y_reb_max + 0.005) as f32;
    cfg_safe.workspace.as_mut().unwrap().keepout_boxes[0].max_m[1] = (y_reb_max + 0.105) as f32;

    let mut rt_ok = common::sim_at(cfg_safe.clone(), &q0);
    rt_ok.rt_executor_owned = true;
    rt_ok.prewarm_rt_buffers();
    let adm_ok = rt_ok.current_admission_stamp();
    let snap_ok = ActionSnapshot::from_inner(&rt_ok, adm_ok, Instant::now() + DEFAULT_ACTION_DEADLINE);
    let PreparedMoveAction::Joint(prep_ok) = prepare_move_to(&snap_ok, &move_joint_body).expect("R1: safe curve must certify") else {
        panic!("expected Joint");
    };
    let base_slot = prep_ok.to_plan_slot(None).unwrap();

    // 2a. Install at live RT max tolerance (+9.5e-5 rad start, +9.5e-4 rad/s vel) -> MUST ACK!
    rt_ok.commanded_positions[0] += 9.5e-5;
    rt_ok.commanded_velocities[0] = 9.5e-4;
    let reply_ok = submit_and_step_slot(&mut rt_ok, PreparedActionKind::MoveToJoint, adm_ok.request_id, base_slot.clone());
    assert!(
        matches!(reply_ok, Reply::Ack { action: Some(_), .. }),
        "R1: live rebuild within certified RT tolerances must ACK, got {reply_ok:?}"
    );

    // 3. Outside tolerance / tampered executable curve -> MUST refuse PLAN_STALE!
    // 3a. Mutated duration_s on PlanSlot (start/target/cert untouched).
    {
        let mut rt_dur = common::sim_at(cfg_safe.clone(), &q0);
        rt_dur.rt_executor_owned = true;
        rt_dur.prewarm_rt_buffers();
        let adm = rt_dur.current_admission_stamp();
        let snap = ActionSnapshot::from_inner(&rt_dur, adm, Instant::now() + DEFAULT_ACTION_DEADLINE);
        let PreparedMoveAction::Joint(prep) = prepare_move_to(&snap, &move_joint_body).unwrap() else { panic!(); };
        let mut tampered = prep.to_plan_slot(None).unwrap();
        if let Primitive::Action(StagedAction::Joint { duration_s, .. }) = &mut tampered.primitive {
            *duration_s += 0.05;
        }
        let reply = submit_and_step_slot(&mut rt_dur, PreparedActionKind::MoveToJoint, adm.request_id, tampered);
        assert!(
            matches!(reply, Reply::Refused { code: "PLAN_STALE", .. }),
            "R1: tampered duration_s must refuse PLAN_STALE via curve digest, got {reply:?}"
        );
    }

    // 3b. Target mutated by 5e-7 rad (R1 requires EXACT target, not 1e-6).
    {
        let mut rt_tgt = common::sim_at(cfg_safe.clone(), &q0);
        rt_tgt.rt_executor_owned = true;
        rt_tgt.prewarm_rt_buffers();
        let adm = rt_tgt.current_admission_stamp();
        let snap = ActionSnapshot::from_inner(&rt_tgt, adm, Instant::now() + DEFAULT_ACTION_DEADLINE);
        let PreparedMoveAction::Joint(prep) = prepare_move_to(&snap, &move_joint_body).unwrap() else { panic!(); };
        let mut tampered = prep.to_plan_slot(None).unwrap();
        if let Primitive::Action(StagedAction::Joint { target, .. }) = &mut tampered.primitive {
            target[0] += 5e-7;
        }
        let reply = submit_and_step_slot(&mut rt_tgt, PreparedActionKind::MoveToJoint, adm.request_id, tampered);
        assert!(
            matches!(reply, Reply::Refused { code: "PLAN_STALE", .. }),
            "R1: target mutated by 5e-7 must refuse PLAN_STALE (exact target required), got {reply:?}"
        );
    }

    // 3c. Outside tolerance: start drift > 1e-4 rad or v0 drift > 1e-3 rad/s -> PLAN_STALE.
    for (drift_q, drift_v, label) in [(1.5e-4f32, 0.0f32, "start>1e-4"), (0.0f32, 1.5e-3f32, "v0>1e-3")] {
        let mut rt_d = common::sim_at(cfg_safe.clone(), &q0);
        rt_d.rt_executor_owned = true;
        rt_d.prewarm_rt_buffers();
        let adm = rt_d.current_admission_stamp();
        let snap = ActionSnapshot::from_inner(&rt_d, adm, Instant::now() + DEFAULT_ACTION_DEADLINE);
        let PreparedMoveAction::Joint(prep) = prepare_move_to(&snap, &move_joint_body).unwrap() else { panic!(); };
        let slot = prep.to_plan_slot(None).unwrap();
        rt_d.commanded_positions[0] += drift_q;
        rt_d.commanded_velocities[0] += drift_v;
        let reply = submit_and_step_slot(&mut rt_d, PreparedActionKind::MoveToJoint, adm.request_id, slot);
        assert!(
            matches!(reply, Reply::Refused { code: "PLAN_STALE", .. }),
            "R1({label}): drift outside certified tolerance must refuse PLAN_STALE, got {reply:?}"
        );
    }

    // 3d. Cartesian sample mutation: mutate an interior sample in PlanSlot::path while keeping start/end identical!
    {
        let mut rt_c = common::sim_at(cfg_safe.clone(), &q0);
        rt_c.rt_executor_owned = true;
        rt_c.prewarm_rt_buffers();
        let end0 = cfg_safe.arm_model.fk_f32(&q0).unwrap();
        let mut goal_p = end0.p;
        goal_p[2] += 0.04;
        let tcp0 = motion::end_to_tcp(&kinematics::Pose { p: goal_p, r: end0.r }, &cfg_safe.tcp_offset);
        let quat0 = kinematics::r_to_quat(&tcp0.r);
        let cart_body = json!({
            "position": [tcp0.p[0], tcp0.p[1], tcp0.p[2]],
            "orientation": {"quat": [quat0[0], quat0[1], quat0[2], quat0[3]]},
            "path": "linear"
        });
        let adm = rt_c.current_admission_stamp();
        let snap = ActionSnapshot::from_inner(&rt_c, adm, Instant::now() + DEFAULT_ACTION_DEADLINE);
        let PreparedMoveAction::Cartesian(prep_c) = prepare_move_to(&snap, &cart_body).unwrap() else {
            panic!("expected Cartesian");
        };
        let mut slot = prep_c.to_plan_slot(None).unwrap();
        assert!(slot.path.len() >= 3, "Cartesian test needs interior sample, len={}", slot.path.len());
        // Rebuild path with middle sample perturbed slightly (still inside workspace & planning limits).
        let mut samples: Vec<[f32; 7]> = slot.path.samples().iter().map(|s| [s[0], s[1], s[2], s[3], s[4], s[5], s[6]]).collect();
        let params: Vec<f64> = slot.path.params().to_vec();
        let mid = samples.len() / 2;
        samples[mid][0] += 0.005;
        slot.path.clear();
        for (q, s) in samples.iter().zip(params.iter()) {
            slot.path.push(q, *s).unwrap();
        }
        let reply = submit_and_step_slot(&mut rt_c, PreparedActionKind::MoveToLinear, adm.request_id, slot);
        assert!(
            matches!(reply, Reply::Refused { code: "PLAN_STALE", .. }),
            "R1: tampered Cartesian interior sample must refuse PLAN_STALE via samples+timing digest, got {reply:?}"
        );
    }
}

