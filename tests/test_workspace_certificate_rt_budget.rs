//! W2-WS RT budget redesign verification suite (V1-V6, T1-T5, and V3 near-boundary sweep histogram).

mod common;

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::chain::{
    ArmModel, ChainJointSpec, ChainSpec, EvalBufs, KinematicChain, RtCertBudget,
    RtWorkspaceCaps, WorkspaceEvaluator, MAX_RT_SWEEP_PARITY_WORK,
};
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, JointState, KeepoutBox, LinkCapsule};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::requests::motion::{
    install_jog_at, prepare_motion, MotionPlanSnapshot, MotionRequest,
};
use armd::safety::{FaultCode, SafetyState};
use armd::tracking::{JointTrackingConfig, JointTrackingJoint, TrackingStrategy};
use armd::{ArmSupervisor, SupervisorInner};
use common::INSPECT;

fn base_cfg() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.torque_guard = None;
    cfg.lease_timeout_ms = 60_000;
    cfg
}

fn build_ndof_model(n: usize) -> (ArmModel, ChainSpec) {
    let mut xml = format!(r#"<robot name="rt_budget_{n}dof"><link name="base_link"/>"#);
    let axes = ["0 0 1", "0 1 0", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "0 0 1", "0 1 0"];
    let xyzs = [
        "0 0 0.08", "0 0 0.06", "0.14 0 0.02", "0.12 0 0.01",
        "0.09 0 0", "0.07 0 0", "0.05 0 0", "0.04 0 0",
    ];
    let mut spec_joints = Vec::with_capacity(n);
    for j in 0..n {
        let parent = if j == 0 { "base_link".to_string() } else { format!("link_{j}") };
        let child = format!("link_{}", j + 1);
        let jname = format!("j{}", j + 1);
        xml.push_str(&format!(
            r#"<link name="{child}"/><joint name="{jname}" type="revolute"><parent link="{parent}"/><child link="{child}"/><origin xyz="{}" rpy="0 0 0"/><axis xyz="{}"/><limit lower="-3.14" upper="3.14" effort="10" velocity="3"/></joint>"#,
            xyzs[j], axes[j]
        ));
        spec_joints.push(ChainJointSpec { urdf_joint: jname, sign: 1.0, offset_rad: 0.0 });
    }
    xml.push_str("</robot>");
    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: format!("link_{n}"),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: spec_joints,
    };
    let model = ArmModel::Chain(Arc::new(KinematicChain::from_urdf_str(&xml, &spec).unwrap()));
    (model, spec)
}

struct OffsetFollowDriver {
    positions: Arc<Mutex<Vec<f32>>>,
    velocities: Arc<Mutex<Vec<f32>>>,
    written: Arc<Mutex<Vec<Vec<JointTarget>>>>,
    offset_j0: f32,
    follow_targets: bool,
}

impl OffsetFollowDriver {
    fn following(q: &[f32], offset_j0: f32) -> Self {
        let mut m = q.to_vec();
        m[0] += offset_j0;
        Self {
            positions: Arc::new(Mutex::new(m)),
            velocities: Arc::new(Mutex::new(vec![0.0; q.len()])),
            written: Arc::new(Mutex::new(Vec::new())),
            offset_j0,
            follow_targets: true,
        }
    }
    fn stationary(q: &[f32], v: &[f32]) -> Self {
        Self {
            positions: Arc::new(Mutex::new(q.to_vec())),
            velocities: Arc::new(Mutex::new(v.to_vec())),
            written: Arc::new(Mutex::new(Vec::new())),
            offset_j0: 0.0,
            follow_targets: false,
        }
    }
}

impl ArmDriver for OffsetFollowDriver {
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities { velocity_feedback: true, enable_feedback: true, ..DriverCapabilities::default() }
    }
    fn enable_state(&self) -> EnableState { EnableState::Enabled }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::from_millis(2)); self.positions.lock().unwrap().len()]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { *out = self.feedback_ages(); }
    fn feedback_all_within(&self, _dof: usize, max_age: Duration) -> bool { Duration::from_millis(2) <= max_age }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let n = self.positions.lock().unwrap().len();
        out.clear();
        out.resize(n, Some(Instant::now()));
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) { self.feedback_instants_into(out); }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let n = self.positions.lock().unwrap().len();
        out.clear();
        out.resize(n, Some(2));
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        let n = self.positions.lock().unwrap().len();
        out.clear();
        out.resize(n, 1);
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::new();
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let pos = self.positions.lock().unwrap();
        let vel = self.velocities.lock().unwrap();
        out.clear();
        for (&p, &v) in pos.iter().zip(vel.iter()) {
            out.push(JointState { position: p, velocity: v, torque: 0.0, temperature: 30.0 });
        }
        Ok(())
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        let pos = self.positions.lock().unwrap();
        let vel = self.velocities.lock().unwrap();
        out.clear();
        for (&p, &v) in pos.iter().zip(vel.iter()) {
            out.push(JointState { position: p, velocity: v, torque: 0.0, temperature: 30.0 });
        }
        Some(())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        self.written.lock().unwrap().push(targets.to_vec());
        if self.follow_targets {
            let mut pos = self.positions.lock().unwrap();
            for (i, t) in targets.iter().enumerate() {
                if i < pos.len() {
                    pos[i] = t.position + if i == 0 { self.offset_j0 } else { 0.0 };
                }
            }
        }
        Ok(())
    }
    fn set_torque(&mut self, _enable: bool) -> Result<(), ArmDriverError> { Ok(()) }
}

/// V6 T1: Shipped B601-DM + 1 distant keep-out (135 slots), `measured = commanded + 1e-4`,
/// child joint move far from boundary on RT Executor -> install MUST succeed in one release
/// using `<= 2` RT cells (failed on `f35cefd3` with WORKSPACE_VIOLATION: 21 × 135 × 6 = 17,010 > 16,384).
#[tokio::test]
async fn t1_child_joint_move_shipped_plus_1_keepout_135slots_measured_offset_1e4() {
    use armd::macro_action::{begin_macro_executor, MacroCtx};
    use armd::rt_core::requests::actions::{BeginMacroSpec, MacroKind};

    let q0 = INSPECT;
    let mut q_goal = q0;
    q_goal[0] += 0.05;
    let mut cfg = base_cfg();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.keepout_boxes.push(KeepoutBox {
        name: "t1_distant_ko".into(),
        min_m: [2.0, 2.0, 2.0],
        max_m: [2.1, 2.1, 2.1],
    });
    {
        let ev = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        assert_eq!(ev.total_slots, 135, "T1 shipped B601-DM + 1 keepout must be exact 135 slots");
    }

    let drv = OffsetFollowDriver::following(&q0, 1e-4);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let s0 = inner.current_admission_stamp();
        inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = {
            let mut m = q0.to_vec();
            m[0] += 1e-4;
            m
        };
        inner.target_positions = q0.to_vec();
    }
    let exec = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start_executor");
    exec.attach_external_reply_sink(Arc::new(|_, _| {
        armd::rt_core::broker::DeliveryDecision::Delivered
    }));
    tokio::time::sleep(Duration::from_millis(60)).await;

    let dl = Instant::now() + Duration::from_secs(10);
    let stamp = sup.capture_admission_stamp();
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&sup, stamp, dl)
        .await
        .expect("action_snapshot");
    let mut begin_spec = BeginMacroSpec::new(MacroKind::Sequence, exec.boot());
    begin_spec.macro_deadline = Some(dl);
    begin_spec.check_workspace_revision = true;
    let (parent_id, _req_id) = begin_macro_executor(&sup, &snap.stamp, begin_spec, dl)
        .await
        .expect("begin_macro_executor");
    let mctx = MacroCtx {
        sup: sup.clone(),
        id: parent_id,
        stamp: snap.stamp.admission,
        deadline: dl,
        phase_timeout_s: 5.0,
        timeout_code: "T1_TIMEOUT",
        timeout_message: "T1 timed out".into(),
    };
    let limits = cfg.limits.clone();
    let res = mctx
        .install_joint_child("t1_child", q_goal.to_vec(), limits, true, None, None)
        .await;
    mctx.finish(
        armd::rt_core::requests::actions::FinishState::Done,
        None,
        None,
        None,
        None,
        armd::rt_core::requests::actions::HeldUpdate::Unchanged,
    )
    .await;
    exec.stop_and_join();
    assert!(
        res.is_ok(),
        "T1: child joint move at 135 slots with measured=cmd+1e-4 MUST succeed off-thread (got {res:?})"
    );
    let cells_used = sup.inner().read().await.tracking.last_tick_cert_cells;
    assert!(cells_used <= 2, "T1: RT install release must use <= 2 cells (got {cells_used})");
}

/// V6 T2: Outside start, two candidates, fresh feedback, lead + fallback, at `110×7`, `K=4` (183),
/// and `K=7` (231) -> MUST NOT fail with `ReturnUnverified` or `ServoNoBrake` from cert budget
/// exhaustion (failed on `f35cefd3`).
#[test]
fn t2_outside_start_two_cands_fresh_feedback_lead_and_fallback_no_return_unverified() {
    for case in ["110x7", "k4_183x6", "k7_231x6"] {
        let (mut cfg, q0, expected_slots) = if case == "110x7" {
            let (model, spec) = build_ndof_model(7);
            let q0: [f32; 7] = [0.0, 0.30, 0.25, 0.15, 0.0, 0.10, 0.0];
            let mut cfg = base_cfg();
            cfg.kinematics = Some(armd::model::KinematicsModel::Urdf);
            cfg.gravity_model = None;
            cfg.gravity_comp = None;
            cfg.model_offsets_rad = None;
            cfg.gripper_policy = None;
            cfg.resting_pose = None;
            cfg.chain = Some(spec);
            cfg.arm_model = model;
            cfg.dof = 7;
            cfg.gripper_joint = None;
            let ws = cfg.workspace.as_mut().unwrap();
            ws.max_reach_m = None;
            ws.link_capsules.clear();
            ws.self_collision_enabled = false;
            ws.self_collision_pairs.clear();
            ws.check_points_end_m = (1..=9).map(|i| [(i as f32) * 0.001, 0.0, 0.0]).collect();
            ws.keepout_boxes = (0..4)
                .map(|bi| {
                    let b = 2.0 + (bi as f32) * 0.15;
                    KeepoutBox { name: format!("t2_ko_{bi}"), min_m: [b, b, b], max_m: [b + 0.05, b + 0.05, b + 0.05] }
                })
                .collect();
            (cfg, q0, 110usize)
        } else {
            let k_boxes = if case == "k4_183x6" { 4usize } else { 7usize };
            let mut cfg = base_cfg();
            let ws = cfg.workspace.as_mut().unwrap();
            for bi in 0..k_boxes {
                let b = 2.0 + (bi as f32) * 0.15;
                ws.keepout_boxes.push(KeepoutBox {
                    name: format!("t2_ko_{bi}"),
                    min_m: [b, b, b],
                    max_m: [b + 0.05, b + 0.05, b + 0.05],
                });
            }
            (cfg, INSPECT, 119 + 16 * k_boxes)
        };

        let p0 = cfg.arm_model.fk_f32(&q0).unwrap().p;
        let mut q_probe = q0;
        q_probe[1] += 0.02;
        let up_sign = if cfg.arm_model.fk_f32(&q_probe).unwrap().p[2] > p0[2] { 1.0f32 } else { -1.0f32 };

        let mut v_nom = vec![0.0f32; 7];
        v_nom[1] = up_sign * 0.30;
        let mut q_nom_next = q0;
        q_nom_next[1] += v_nom[1] * 0.02;
        let mut q_traj_end = q0;
        q_traj_end[1] += v_nom[1] * 0.20;
        let mut q_meas = q0;
        q_meas[1] -= up_sign * 0.004;

        let p_nom_next = cfg.arm_model.fk_f32(&q_nom_next).unwrap().p;
        let mut q_lead_est = q_nom_next;
        q_lead_est[1] += up_sign * 0.015;
        let p_lead_est = cfg.arm_model.fk_f32(&q_lead_est).unwrap().p;
        assert!(p_nom_next[2] > p0[2] + 5e-4, "{case}: nominal step must escape upward");

        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        let arm_dof = cfg.arm_dof();
        while jt.joints.len() < arm_dof {
            jt.joints.push(JointTrackingJoint::default());
        }
        jt.joints.truncate(arm_dof);
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::Position;
        }
        jt.joints[1].strategy = TrackingStrategy::PositionLead;
        jt.joints[1].lag_s = 0.05;
        jt.joints[1].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);
        cfg.limits[1].max_acceleration = 25.0;

        // Subcase A: cand 0 (with lead) enters ceiling keepout while cand 1 (zero lead) escapes floor_z.
        {
            let mut cfg_a = cfg.clone();
            let ws = cfg_a.workspace.as_mut().unwrap();
            ws.floor_z_m = (p0[2] + 0.005) as f32;
            ws.box_min_m = [-2.0, -2.0, -2.0];
            ws.box_max_m = [2.0, 2.0, 2.0];
            let z_cut = 0.5 * (p_nom_next[2] + p_lead_est[2]);
            let x_span = (p_lead_est[0] - p_nom_next[0]).abs().max(0.05);
            let y_span = (p_lead_est[1] - p_nom_next[1]).abs().max(0.05);
            ws.keepout_boxes[0] = KeepoutBox {
                name: "t2_lead_cap".into(),
                min_m: [(p_lead_est[0] - x_span) as f32, (p_lead_est[1] - y_span) as f32, z_cut as f32],
                max_m: [(p_lead_est[0] + x_span) as f32, (p_lead_est[1] + y_span) as f32, (z_cut + 0.25) as f32],
            };
            let ev = WorkspaceEvaluator::new_with_tcp(&cfg_a.arm_model, ws, &cfg_a.camera_mount, cfg_a.tcp_offset);
            assert_eq!(ev.total_slots, expected_slots, "{case}/A: slot count mismatch");

            let drv = OffsetFollowDriver::stationary(&q_meas, &[0.0; 7]);
            let mut inner = SupervisorInner::new(cfg_a.clone()).with_driver(Box::new(drv));
            inner.lease_enabled = false;
            inner.rt_executor_owned = true;
            let s = inner.current_admission_stamp();
            inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
            inner.measured_positions = q_meas.to_vec();
            inner.commanded_positions = q0.to_vec();
            inner.target_positions = q0.to_vec();
            inner.commanded_velocities = v_nom.clone();
            inner.prewarm_rt_buffers();
            let traj = armd::trajectory::TrajectoryPlanner::plan(
                &q0, &v_nom, &q_traj_end, &v_nom, Some(0.2), &cfg_a.limits,
            ).unwrap();
            let _ = inner.safety.mark_motion_started();
            inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
            inner.tracking.record_issued(q0.to_vec(), v_nom.clone());

            inner.begin_release_cert_budget();
            let obs = inner.tick(0.02);
            inner.end_release_cert_budget();
            assert_ne!(obs.fault.as_ref().map(|f| f.code), Some(FaultCode::ServoNoBrake), "T2({case}/A): {:?}", obs.fault);
            assert!(!obs.fault.as_ref().is_some_and(|f| f.message.contains("return_unverified")), "T2({case}/A): {:?}", obs.fault);
        }

        // Subcase B: both lead candidates blocked -> same-tick braking fallback MUST succeed without ServoNoBrake.
        {
            let mut cfg_b = cfg.clone();
            let ws = cfg_b.workspace.as_mut().unwrap();
            ws.floor_z_m = (p0[2] + 0.005) as f32;
            ws.box_min_m = [-2.0, -2.0, -2.0];
            ws.box_max_m = [2.0, 2.0, 2.0];
            let z_block = 0.5 * (p0[2] + p_nom_next[2]);
            let x_span = (p_lead_est[0] - p0[0]).abs().max(0.08);
            let y_span = (p_lead_est[1] - p0[1]).abs().max(0.08);
            ws.keepout_boxes[0] = KeepoutBox {
                name: "t2_block_up".into(),
                min_m: [(p0[0] - x_span) as f32, (p0[1] - y_span) as f32, z_block as f32],
                max_m: [(p0[0] + x_span) as f32, (p0[1] + y_span) as f32, (z_block + 0.30) as f32],
            };
            let ev = WorkspaceEvaluator::new_with_tcp(&cfg_b.arm_model, ws, &cfg_b.camera_mount, cfg_b.tcp_offset);
            assert_eq!(ev.total_slots, expected_slots, "{case}/B: slot count mismatch");

            let drv = OffsetFollowDriver::stationary(&q_meas, &[0.0; 7]);
            let written = drv.written.clone();
            let mut inner = SupervisorInner::new(cfg_b.clone()).with_driver(Box::new(drv));
            inner.lease_enabled = false;
            inner.rt_executor_owned = true;
            let s = inner.current_admission_stamp();
            inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
            inner.measured_positions = q_meas.to_vec();
            inner.commanded_positions = q0.to_vec();
            inner.target_positions = q0.to_vec();
            inner.commanded_velocities = v_nom.clone();
            inner.prewarm_rt_buffers();
            let traj = armd::trajectory::TrajectoryPlanner::plan(
                &q0, &v_nom, &q_traj_end, &v_nom, Some(0.2), &cfg_b.limits,
            ).unwrap();
            let _ = inner.safety.mark_motion_started();
            inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
            inner.tracking.record_issued(q0.to_vec(), v_nom.clone());

            inner.begin_release_cert_budget();
            let obs = inner.tick(0.02);
            inner.end_release_cert_budget();
            assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "T2({case}/B): {:?}", obs.safety_state);
            assert_ne!(obs.fault.as_ref().map(|f| f.code), Some(FaultCode::ServoNoBrake), "T2({case}/B): {:?}", obs.fault);
            assert!(!obs.fault.as_ref().is_some_and(|f| f.message.contains("return_unverified")), "T2({case}/B): {:?}", obs.fault);
            assert!(!written.lock().unwrap().is_empty(), "T2({case}/B): braking frame must be emitted");
        }
    }
}

/// V6 T3 (Differential): Across outside-start geometries (119, 135, 183, 256, >256 slots) and
/// FK budgets, every step rejected by `rt_step_cert_or_sweep` MUST also be rejected by 1.6.1
/// `sweep_linear_step_rt` (`RT reject => 1.6.1 reject`), while RT 1-cell proof strictly adds
/// acceptances on valid constant-depth / monotone escapes.
#[test]
fn t3_differential_rt_outside_start_reject_implies_161_sweep_reject() {
    let q0 = INSPECT;
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
    let mut total_cases = 0usize;
    let mut rt_added_accepts = 0usize;

    for (label, k_boxes, extra_pts) in [
        ("119", 0usize, 0usize),
        ("135", 1, 0),
        ("183", 4, 0),
        ("256", 9, 8),
        ("368_gt256", 16, 8),
    ] {
        let mut cfg = base_cfg();
        let ws = cfg.workspace.as_mut().unwrap();
        if extra_pts > 0 {
            ws.max_reach_m = None;
            ws.link_capsules.clear();
            ws.self_collision_enabled = false;
            ws.self_collision_pairs.clear();
            ws.check_points_end_m = (1..=15).map(|i| [i as f32 * 0.001, 0.0, 0.0]).collect();
        }
        ws.floor_z_m = (p0[2] + 0.008) as f32; // start 8 mm below floor_z (outside!)
        ws.keepout_boxes.clear();
        for bi in 0..k_boxes {
            if bi == 0 {
                // Near-boundary keepout corner right next to p0 to exercise unresolved cells & subdivision.
                ws.keepout_boxes.push(KeepoutBox {
                    name: "t3_near_ko".into(),
                    min_m: [(p0[0] + 0.012) as f32, (p0[1] - 0.08) as f32, (p0[2] - 0.15) as f32],
                    max_m: [(p0[0] + 0.15) as f32, (p0[1] + 0.08) as f32, (p0[2] + 0.15) as f32],
                });
            } else {
                let b = 2.0 + bi as f32 * 0.15;
                ws.keepout_boxes.push(KeepoutBox {
                    name: format!("t3_far_{bi}"),
                    min_m: [b, b, b],
                    max_m: [b + 0.05, b + 0.05, b + 0.05],
                });
            }
        }
        let ws_ref = cfg.workspace.as_ref().unwrap();
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&cfg.arm_model, ws_ref, &cfg.camera_mount, cfg.tcp_offset);
        let eval = WorkspaceEvaluator::new_with_tcp_in(
            &cfg.arm_model, ws_ref, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
        );
        let n = eval.total_slots;
        let arm_dof = cfg.arm_model.arm_dof();
        let mut c_a = eval.alloc_buf();
        eval.eval_into(&q0, &mut c_a, "t3").unwrap();
        let md_init = eval.init_min_depths(&c_a);

        // Diverse deterministic steps from q0: pure J1 rotation (constant Z!), upward escape,
        // downward deepening, diagonal toward keepout, large step (subdivision), tiny step, stationary.
        let deltas: &[[f32; 7]] = &[
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],   // pure J1 rotation: cert proves in 1 cell, small-budget sweep rejects!
            [0.12, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, -0.02, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, -0.08, 0.04, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.08, -0.04, 0.0, 0.0, 0.0, 0.0],
            [0.03, -0.03, 0.03, -0.02, 0.02, -0.02, 0.0],
            [-0.04, 0.05, -0.05, 0.03, -0.03, 0.03, 0.0],
            [0.01, -0.005, 0.005, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, -0.06, 0.04, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.06, -0.04, 0.0, 0.0, 0.0],
        ];
        for dq in deltas {
            let mut q_b = q0;
            for i in 0..7 { q_b[i] += dq[i]; }
            for &fk_cap in &[1usize, 4, 16, 64] {
                for &cert_cells in &[0usize, 1] {
                    total_cases += 1;
                    let mut md_rt = md_init.as_slice()[..n].to_vec();
                    let mut sw_rt = fk_cap;
                    let mut cb = RtCertBudget::for_cells(cert_cells, n, arm_dof);
                    let rt_res = SupervisorInner::test_rt_step_cert_or_sweep(
                        &eval, &q0, &q_b, &c_a.as_slice()[..n], &mut md_rt, &mut sw_rt, fk_cap, &mut cb, "t3", &mut bufs,
                    );

                    let mut md_161 = md_init.as_slice()[..n].to_vec();
                    let mut sw_161 = fk_cap;
                    let res_161 = eval.sweep_linear_step_bufs_rt(
                        &q0, &q_b, &c_a.as_slice()[..n], &mut md_161, &mut sw_161, fk_cap, "t3", &mut bufs,
                    );

                    if rt_res.is_err() {
                        assert!(
                            res_161.is_err(),
                            "T3 VIOLATION ({label}, fk_cap={fk_cap}, cert_cells={cert_cells}, dq={dq:?}): RT rejected ({rt_res:?}) while 1.6.1 sweep ACCEPTED!"
                        );
                    } else if res_161.is_err() {
                        rt_added_accepts += 1;
                    }
                }
            }
        }
        eval.recycle(&mut bufs);
    }
    assert!(total_cases >= 400, "expected broad differential grid, ran {total_cases}");
    assert!(
        rt_added_accepts > 0,
        "T3: 1-cell outside-start proof should strictly add at least one acceptance (e.g. pure J1 rotation under tight FK cap)"
    );
}

/// V6 T4: Total RT evaluator calls per release (including endpoint FKs, point evals, bridge, lead,
/// and fallback) stay strictly `<= derived caps` at 119, 135, 183, 256×6, and 256×8 slots.
#[test]
fn t4_evaluator_calls_per_release_bounded_at_119_135_183_256_incl_endpoint_fks() {
    let make_case = |label: &'static str| -> (ArmConfig, Vec<f32>, usize, usize) {
        if label == "256x8" {
            let (model, spec) = build_ndof_model(8);
            let q0 = vec![0.10f32, -0.40, 0.50, -0.30, 0.20, -0.25, 0.15, -0.10];
            let mut cfg = base_cfg();
            cfg.kinematics = Some(armd::model::KinematicsModel::Urdf);
            cfg.gravity_model = None;
            cfg.gravity_comp = None;
            cfg.model_offsets_rad = None;
            cfg.gripper_policy = None;
            cfg.damiao_gripper = None;
            cfg.damiao_ranges = None;
            cfg.control_mode = None;
            cfg.expected_timeout_counts = None;
            cfg.servo_max_velocity = None;
            cfg.backlash_approach = None;
            cfg.grasp = None;
            cfg.resting_pose = None;
            cfg.zero_reference = None;
            cfg.camera_mount = armd::model::CameraMount::default();
            cfg.base_check_points_end_m.clear();
            cfg.permanent_tool_check_points_end_m.clear();
            cfg.transient_payload_check_points_end_m.clear();
            cfg.chain = Some(spec);
            cfg.arm_model = model;
            cfg.dof = 8;
            cfg.joint_names = (1..=8).map(|i| format!("j{i}")).collect();
            cfg.gripper_joint = None;
            cfg.limits = (1..=8)
                .map(|i| armd::model::JointLimit::new(format!("j{i}"), -std::f32::consts::PI, std::f32::consts::PI, 3.0, 15.0))
                .collect();
            cfg.home_positions = vec![0.0; 8];
            let ws = cfg.workspace.as_mut().unwrap();
            ws.max_reach_m = None;
            ws.self_collision_enabled = false;
            ws.self_collision_pairs.clear();
            let pts: Vec<[f32; 3]> = (1..=7).map(|i| [(i as f32) * 0.002, 0.0, 0.0]).collect();
            ws.check_points_end_m = pts.clone();
            ws.link_capsules = (1..=8)
                .map(|i| LinkCapsule {
                    id: format!("t4_cap_{i}"),
                    frame: format!("link_{i}"),
                    a_m: [0.0; 3],
                    b_m: [0.04, 0.0, 0.0],
                    radius_m: 0.025,
                })
                .collect();
            ws.keepout_boxes = (0..9)
                .map(|bi| {
                    let b = 2.0 + bi as f32 * 0.15;
                    KeepoutBox { name: format!("t4_ko_{bi}"), min_m: [b, b, b], max_m: [b + 0.05, b + 0.05, b + 0.05] }
                })
                .collect();
            cfg.base_check_points_end_m = pts;
            return (cfg, q0, 256, 8);
        }
        let mut cfg = base_cfg();
        let expected_slots = match label {
            "119x6" => 119,
            "135x6" => {
                cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox { name: "t4_ko_0".into(), min_m: [2.0; 3], max_m: [2.1; 3] });
                135
            }
            "183x6" => {
                let ws = cfg.workspace.as_mut().unwrap();
                for bi in 0..4 {
                    let b = 2.0 + bi as f32 * 0.15;
                    ws.keepout_boxes.push(KeepoutBox { name: format!("t4_ko_{bi}"), min_m: [b; 3], max_m: [b + 0.05; 3] });
                }
                183
            }
            "256x6" => {
                let pts: Vec<[f32; 3]> = (1..=15).map(|i| [i as f32 * 0.001, 0.0, 0.0]).collect();
                cfg.camera_mount = armd::model::CameraMount::default();
                cfg.base_check_points_end_m = pts.clone();
                cfg.permanent_tool_check_points_end_m.clear();
                cfg.transient_payload_check_points_end_m.clear();
                let ws = cfg.workspace.as_mut().unwrap();
                ws.max_reach_m = None;
                ws.link_capsules.clear();
                ws.self_collision_enabled = false;
                ws.self_collision_pairs.clear();
                ws.check_points_end_m = pts;
                ws.keepout_boxes = (0..9)
                    .map(|bi| {
                        let b = 2.0 + bi as f32 * 0.15;
                        KeepoutBox { name: format!("t4_ko_{bi}"), min_m: [b; 3], max_m: [b + 0.05; 3] }
                    })
                    .collect();
                256
            }
            _ => unreachable!(),
        };
        (cfg, INSPECT.to_vec(), expected_slots, 6)
    };

    for label in ["119x6", "135x6", "183x6", "256x6", "256x8"] {
        let (mut cfg, q0, expected_slots, expected_dof) = make_case(label);
        let p0 = cfg.arm_model.fk_f32(&q0).unwrap().p;
        let ws = cfg.workspace.as_mut().unwrap();
        // Put floor 5 mm above p0 so install bridge + lead + fallback exercise outside-start paths!
        ws.floor_z_m = (p0[2] + 0.005) as f32;
        // Enable PositionLead.
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        while jt.joints.len() < expected_dof {
            jt.joints.push(JointTrackingJoint::default());
        }
        jt.joints.truncate(expected_dof);
        for j in &mut jt.joints { j.strategy = TrackingStrategy::Position; }
        jt.joints[0].strategy = TrackingStrategy::PositionLead;
        jt.joints[0].lag_s = 0.05;
        jt.joints[0].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);

        let caps = RtWorkspaceCaps::derive(expected_slots, expected_dof);
        assert!(
            caps.parity_sweep_fks * expected_slots * expected_dof <= MAX_RT_SWEEP_PARITY_WORK,
            "T4({label}): parity work {} exceeded 64*135*6={MAX_RT_SWEEP_PARITY_WORK}",
            caps.parity_sweep_fks * expected_slots * expected_dof
        );
        if expected_slots <= 135 {
            assert_eq!(caps.parity_sweep_fks, 64, "T4({label}): <=135 slots must keep 64 FK parity");
            assert_eq!(caps.bridge_cells, 2, "T4({label}): <=135 slots must allow 2 bridge cells");
        } else {
            assert_eq!(caps.bridge_cells, 1, "T4({label}): >135 slots must cap bridge at 1 cell");
        }

        // 1. Direct sweep_linear_step_rt check: with budget B, actual `eval_into_slice_rt` calls <= B (incl. endpoint FK!).
        {
            let ws_ref = cfg.workspace.as_ref().unwrap();
            let mut bufs = EvalBufs::default();
            bufs.prepare_for(&cfg.arm_model, ws_ref, &cfg.camera_mount, cfg.tcp_offset);
            let eval = WorkspaceEvaluator::new_with_tcp_in(
                &cfg.arm_model, ws_ref, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
            );
            assert_eq!(eval.total_slots, expected_slots, "T4({label}): slot count");
            let mut c0 = eval.alloc_buf();
            eval.eval_into(&q0, &mut c0, "t4").unwrap();
            let mut md = eval.init_min_depths(&c0);
            let mut q_big = q0.clone();
            q_big[0] += 0.45; // large step forcing subdivision
            let mut rem = caps.parity_sweep_fks;
            EvalBufs::reset_rt_eval_counts();
            let _ = eval.sweep_linear_step_bufs_rt(
                &q0, &q_big, c0.as_slice(), md.as_mut_slice(), &mut rem, caps.parity_sweep_fks, "t4", &mut bufs,
            );
            eval.recycle(&mut bufs);
            let charged = caps.parity_sweep_fks - rem;
            assert_eq!(
                EvalBufs::rt_fk_eval_count(), charged,
                "T4({label}): actual eval_into_slice_rt calls ({}) must match charged FKs ({charged}) including endpoint FK",
                EvalBufs::rt_fk_eval_count()
            );
            assert!(EvalBufs::rt_fk_eval_count() <= caps.parity_sweep_fks);
        }

        // 2. Full single-release budget check: install bridge + lead + fallback in ONE release.
        {
            let mut q_probe = q0.clone();
            q_probe[1] += 0.02;
            let up_sign = if cfg.arm_model.fk_f32(&q_probe).unwrap().p[2] > p0[2] { 1.0f32 } else { -1.0f32 };
            let mut q_up = q0.clone();
            q_up[1] += up_sign * 0.06;
            let drv = OffsetFollowDriver::stationary(&q0, &vec![0.0; q0.len()]);
            let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
            inner.lease_enabled = false;
            inner.rt_executor_owned = true;
            let s0 = inner.current_admission_stamp();
            inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
            inner.commanded_positions = q0.clone();
            inner.measured_positions = q0.clone();
            inner.target_positions = q0.clone();
            inner.prewarm_rt_buffers();
            inner.tracking.record_issued(q0.clone(), vec![0.0; q0.len()]);

            let msnap = MotionPlanSnapshot::from_supervisor(&inner);
            let plan = prepare_motion(&msnap, &MotionRequest::jog(q_up.clone(), Some(0.4), None))
                .expect("T4 off-thread prepare");
            inner.measured_positions[0] += 1e-4; // distinct bridge

            inner.begin_release_cert_budget();
            let s1 = inner.current_admission_stamp();
            let boot = inner.boot_id();
            let _ = install_jog_at(&mut inner, s1, &plan.slot, plan.heap_traj, None, false, boot, Instant::now());
            let _ = inner.tick(0.02);
            inner.end_release_cert_budget();

            let max_cells = caps.bridge_cells + caps.lead_cert_cells + caps.fallback_cert_cells;
            // Max FK calls: 3 bridge point evals + bridge_cells midpoint FKs + parity_sweep_fks
            // + up to 1 endpoint FK per cert-accepted outside step (lead_cert_cells + fallback_cert_cells).
            let max_fks = 3 + caps.bridge_cells + caps.parity_sweep_fks + caps.lead_cert_cells + caps.fallback_cert_cells;
            assert!(
                inner.release_cert_cells_used() <= max_cells,
                "T4({label}): cert cells {} > cap {max_cells}",
                inner.release_cert_cells_used()
            );
            assert!(
                inner.release_raw_cert_cells_used() <= max_cells,
                "T4({label}): raw eval_cell_rt count {} > cap {max_cells}",
                inner.release_raw_cert_cells_used()
            );
            assert!(
                inner.release_fk_evals_used() <= max_fks,
                "T4({label}): raw FK eval count {} > release cap {max_fks}",
                inner.release_fk_evals_used()
            );
            assert!(
                inner.tracking.last_tick_sweep_evals <= caps.parity_sweep_fks,
                "T4({label}): last_tick_sweep_evals {} > parity cap {}",
                inner.tracking.last_tick_sweep_evals,
                caps.parity_sweep_fks
            );
        }
    }
}

/// V6 T5 (Static): No quintic certification symbol is defined for RT or reachable from any RT
/// install / tick path (`certify_quintic_inline_rt`, `check_workspace_quintic_inline_rt`,
/// `MAX_RT_{INSTALL,LEAD,FALLBACK,RELEASE}_CERT_WORK` deleted; `certify_quintic_from_measured`
/// never called inside RT install or per-tick functions).
#[test]
fn t5_static_no_quintic_cert_symbol_reachable_from_rt_install_paths() {
    let cert_rs = include_str!("../src/chain/workspace_certificate.rs");
    let ws_rs = include_str!("../src/supervisor/workspace.rs");
    let actions_rs = include_str!("../src/rt_core/requests/actions.rs");
    let motion_rs = include_str!("../src/rt_core/requests/motion.rs");
    let streams_rs = include_str!("../src/supervisor/streams/mod.rs");
    let tracking_rs = include_str!("../src/tracking.rs");

    for (name, src) in [
        ("workspace_certificate.rs", cert_rs),
        ("supervisor/workspace.rs", ws_rs),
        ("requests/actions.rs", actions_rs),
        ("requests/motion.rs", motion_rs),
        ("streams/mod.rs", streams_rs),
        ("tracking.rs", tracking_rs),
    ] {
        for forbidden in [
            "certify_quintic_inline_rt",
            "check_workspace_quintic_inline_rt",
            "MAX_RT_INSTALL_CERT_WORK",
            "MAX_RT_LEAD_CERT_WORK",
            "MAX_RT_FALLBACK_CERT_WORK",
            "MAX_RT_RELEASE_CERT_WORK",
        ] {
            assert!(
                !src.contains(forbidden),
                "T5: forbidden V4 symbol `{forbidden}` still present in {name}"
            );
        }
    }

    // Verify off-thread trajectory certification functions are NEVER called inside RT install or tick functions.
    let extract_fn_body = |src: &str, fn_sig: &str| -> String {
        let start = src.find(fn_sig).unwrap_or_else(|| panic!("T5: missing fn `{fn_sig}`"));
        let rest = &src[start..];
        let brace = rest.find('{').expect("fn opening brace");
        let mut depth = 0usize;
        let mut end = rest.len();
        for (idx, ch) in rest[brace..].char_indices() {
            match ch {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        end = brace + idx + 1;
                        break;
                    }
                }
                _ => {}
            }
        }
        rest[..end].to_string()
    };

    let rt_fns: &[(&str, &str)] = &[
        (actions_rs, "fn validate_approach_leg_rt("),
        (actions_rs, "fn verify_rt_quintic_cert("),
        (actions_rs, "fn install_move_cartesian_slot_rt("),
        (actions_rs, "fn install_move_joint_rt("),
        (actions_rs, "fn install_macro_child_slot_rt("),
        (motion_rs, "fn verify_motion_measured_terminal("),
        (motion_rs, "fn commit_quintic_slot("),
        (motion_rs, "pub fn install_park_at("),
        (ws_rs, "pub(crate) fn rt_step_cert_or_sweep("),
        (ws_rs, "pub(crate) fn check_measured_start_bridge_rt("),
        (streams_rs, "pub(super) fn servo_step_workspace_rt("),
        (tracking_rs, "fn compute_position_lead_output_inline_with_bufs("),
        (tracking_rs, "pub(crate) fn compute_lead_ramp_out_inline("),
        (tracking_rs, "pub(crate) fn tracking_fallback_compute_inline("),
    ];
    for &(src, sig) in rt_fns {
        let body = extract_fn_body(src, sig);
        for off_thread_sym in [
            "certify_quintic_from_measured",
            "certify_cartesian_path_from_measured",
            "build_prepared_quintic_off_lock",
            "plan_cartesian_certified_off_lock",
        ] {
            assert!(
                !body.contains(off_thread_sym),
                "T5: RT path `{sig}` must NEVER call off-thread certifier `{off_thread_sym}`"
            );
        }
    }
}

/// V1: Child Cartesian same-side approach leg carries off-thread `return_cert` + `approach_cert`
/// (closing Unverified Item #1), and a late child result after macro cancellation cannot arm a
/// cancelled step.
#[tokio::test]
async fn v1_child_cartesian_approach_certified_and_late_result_cannot_arm_cancelled_step() {
    use armd::backlash::{DescentRules, Request as BacklashRequest};
    use armd::macro_action::{begin_macro_executor, FinalApproach, MacroCtx};
    use armd::motion::{GoalFrame, GoalSpec, Speed};
    use armd::rt_core::requests::actions::{BeginMacroSpec, MacroKind};

    let q0 = INSPECT;
    let cfg = base_cfg();
    let end0 = cfg.arm_model.fk_f32(&q0).unwrap();
    let mut goal = end0;
    goal.p[0] += 0.025; // small straight Cartesian move with same-side backlash approach

    let drv = OffsetFollowDriver::following(&q0, 1e-4);
    let sup = Arc::new(ArmSupervisor::new(cfg.clone()).with_driver(Box::new(drv)));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let s0 = inner.current_admission_stamp();
        inner.check_admission(s0).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.commanded_positions = q0.to_vec();
        inner.measured_positions = {
            let mut m = q0.to_vec();
            m[0] += 1e-4;
            m
        };
        inner.target_positions = q0.to_vec();
    }
    let exec = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("start_executor");
    exec.attach_external_reply_sink(Arc::new(|_, _| {
        armd::rt_core::broker::DeliveryDecision::Delivered
    }));
    tokio::time::sleep(Duration::from_millis(60)).await;

    let dl = Instant::now() + Duration::from_secs(10);
    let stamp = sup.capture_admission_stamp();
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&sup, stamp, dl)
        .await
        .expect("action_snapshot");
    let mut begin_spec = BeginMacroSpec::new(MacroKind::Grasp, exec.boot());
    begin_spec.macro_deadline = Some(dl);
    begin_spec.check_workspace_revision = true;
    let (parent_id, _) = begin_macro_executor(&sup, &snap.stamp, begin_spec, dl)
        .await
        .expect("begin_macro_executor");
    let mctx = MacroCtx {
        sup: sup.clone(),
        id: parent_id,
        stamp: snap.stamp.admission,
        deadline: dl,
        phase_timeout_s: 5.0,
        timeout_code: "V1_TIMEOUT",
        timeout_message: "V1 timed out".into(),
    };
    // 1. Child Cartesian move with same-side approach leg MUST succeed off-thread with zero RT quintic cert.
    let approach = Some(FinalApproach {
        use_: "grasp_final",
        request: BacklashRequest::SameSide,
        rules: DescentRules::default(),
    });
    let res = mctx
        .move_arm_staged_in_with_table_guarded(
            GoalFrame::EndLink,
            "v1_approach",
            GoalSpec::Absolute { p: goal.p, r: Some(goal.r) },
            Speed::default(),
            approach,
            None,
            None,
        )
        .await;
    assert!(res.is_ok(), "V1: child Cartesian move with same-side approach must succeed: {res:?}");

    // 2. Cancel the parent macro via FinishMacro(Cancelled), then attempt a late child joint move:
    //    MUST return Stop::Cancelled and NEVER arm a child trajectory!
    mctx.finish(
        armd::rt_core::requests::actions::FinishState::Cancelled,
        Some("STOPPED"),
        Some("cancelled before late child".into()),
        None,
        None,
        armd::rt_core::requests::actions::HeldUpdate::Unchanged,
    )
    .await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    let mut q_late = q0;
    q_late[0] -= 0.03;
    let late_res = mctx
        .install_joint_child("v1_late", q_late.to_vec(), cfg.limits.clone(), true, None, None)
        .await;
    let macro_alive_after = sup.hub().latest().is_some_and(|s| s.rt.owner.macro_state.alive);
    exec.stop_and_join();
    assert!(
        matches!(late_res, Err((armd::macro_action::Stop::Cancelled, false))),
        "V1: late child after cancel MUST NOT arm a cancelled step (got {late_res:?})"
    );
    assert!(!macro_alive_after, "macro must remain cancelled");
}

/// V3: Measure `last_tick_sweep_evals` histogram over simulated near-boundary replays at K=0 (119),
/// K=1 (135), and K=4 (183) with PositionLead + fresh lagging feedback (for 1.6.3 cap decision).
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
        // Query lowest Z across all check points & link capsules at q0 so near-boundary floor is exact!
        let min_z_q0 = {
            let mut probe = ws.clone();
            probe.floor_z_m = -2.0;
            probe.keepout_boxes.clear();
            let ev_p = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, &probe, &cfg.camera_mount, cfg.tcp_offset);
            let mut c_p = ev_p.alloc_buf();
            ev_p.eval_into(&q0, &mut c_p, "probe").unwrap();
            (0..ev_p.num_geoms)
                .map(|gi| -2.0 + c_p.as_slice()[gi * ev_p.slots_per_geom])
                .fold(p0[2], f64::min)
        };
        // Place floor 1.0 mm below the lowest geometry at q0 (tight near-boundary inside grazing!)
        // and keepout box 1.5 mm beside p0 so PositionLead triggers real sweep subdivisions.
        ws.floor_z_m = (min_z_q0 - 0.001) as f32;
        ws.keepout_boxes.clear();
        for bi in 0..k_boxes {
            if bi == 0 {
                ws.keepout_boxes.push(KeepoutBox {
                    name: "near_wall".into(),
                    min_m: [(p0[0] + 0.0015) as f32, (p0[1] - 0.25) as f32, (p0[2] - 0.15) as f32],
                    max_m: [(p0[0] + 0.15) as f32, (p0[1] + 0.25) as f32, (p0[2] + 0.15) as f32],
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

        let mut samples_inside = Vec::new();
        let mut samples_outside = Vec::new();
        // Replay 1: fast parallel-to-floor near-boundary J1 sweep (inside, 1.0 mm above floor_z,
        // 1.5 mm from keepout wall) with live PositionLead + lagging feedback.
        let mut q_end = q0;
        q_end[0] += 0.60;
        let traj = armd::trajectory::TrajectoryPlanner::plan(&q0, &[0.0; 7], &q_end, &[0.0; 7], Some(0.6), &cfg.limits).unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        inner.tracking.record_issued(q0.to_vec(), vec![0.0; 7]);
        for _ in 0..40 {
            inner.begin_release_cert_budget();
            let obs = inner.tick(0.02);
            inner.end_release_cert_budget();
            samples_inside.push(inner.tracking.last_tick_sweep_evals);
            assert!(inner.tracking.last_tick_sweep_evals <= caps.parity_sweep_fks);
            if matches!(obs.safety_state, SafetyState::Fault(_)) { break; }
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
        for _ in 0..40 {
            inner2.begin_release_cert_budget();
            let obs = inner2.tick(0.02);
            inner2.end_release_cert_budget();
            samples_outside.push(inner2.tracking.last_tick_sweep_evals);
            assert!(inner2.tracking.last_tick_sweep_evals <= caps.parity_sweep_fks);
            if matches!(obs.safety_state, SafetyState::Fault(_)) { break; }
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
        let b11_20 = samples.iter().filter(|&&v| (11..=20).contains(&v)).count();
        let b21_40 = samples.iter().filter(|&&v| (21..=40).contains(&v)).count();
        let b41_plus = samples.iter().filter(|&&v| v > 40).count();
        println!(
            "V3_SWEEP_HIST ({label}, cap={}): ticks={n} (in={}, out={}) min={min_v} p50={p50} p95={p95} p99={p99} max={max_v} (max_in={max_in}, max_out={max_out}) | buckets [0]={b0} [1..4]={b1_4} [5..10]={b5_10} [11..20]={b11_20} [21..40]={b21_40} [41+]={b41_plus}",
            caps.parity_sweep_fks,
            samples_inside.len(),
            samples_outside.len(),
        );
        assert!(max_v > 0, "V3({label}): near-boundary replay with PositionLead must execute nonzero sweep evals");
    }
}
