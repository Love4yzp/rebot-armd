use super::{counted, Fixture};
use armd::chain::{
    CertCurveKind, EvalBufs, ReturnCertificate, RtCertBudget, RtWorkspaceCaps, WorkspaceEvaluator,
    WorkspaceFailureRt, MAX_RT_CERT_SLOTS,
};
use armd::kinematics::WorkspaceViolationDetail;
use armd::model::{ArmConfig, JointLimit, KinematicsModel};
use armd::rt_core::broker::{BootId, Capacities, ClientId, Submit};
use armd::rt_core::ops::{CommitCtx, CoreOps, PlanSlot, ReleaseFixture};
use armd::rt_core::requests::motion::{
    prepare_motion, stage_jog, MotionPlanSnapshot, MotionRequest,
};
use armd::trajectory::MultiJointQuinticTrajectory;
use armd::SupervisorInner;
use std::time::{Duration, Instant};

pub(super) struct StepInputs<'a> {
    pub outside_clearance: &'a [f64],
    pub outside_depths: &'a [f64],
    pub grazing_clearance: &'a [f64],
    pub grazing_depths: &'a [f64],
    pub failure: &'a WorkspaceFailureRt,
    pub bufs: &'a mut EvalBufs,
    pub min_d: &'a mut [f64],
    pub detail: &'a mut WorkspaceViolationDetail,
}

pub(super) struct ProductionProbe<'a> {
    fixture: &'a Fixture,
    owner: SupervisorInner,
    caps: RtWorkspaceCaps,
    bridge_cert: ReturnCertificate,
    bridge_measured: Vec<f32>,
    outside_target: Vec<f32>,
    grazing_target: Vec<f32>,
    grazing_bisections: usize,
}

fn owner(fixture: &Fixture) -> SupervisorInner {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.torque_guard = None;
    cfg.joint_tracking = None;
    cfg.tcp_offset = [0.0; 3];
    cfg.workspace = Some(fixture.ws.clone());
    cfg.camera_mount = fixture.cam.clone();
    cfg.arm_model = fixture.model.clone();
    cfg.base_check_points_end_m
        .clone_from(&fixture.ws.check_points_end_m);
    cfg.permanent_tool_check_points_end_m.clear();
    cfg.transient_payload_check_points_end_m.clear();
    if let Some(spec) = &fixture.chain_spec {
        cfg.kinematics = Some(KinematicsModel::Urdf);
        cfg.chain = Some(spec.clone());
        cfg.dof = fixture.expected_dof;
        cfg.gripper_joint = None;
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
        cfg.joint_names = (1..=cfg.dof).map(|j| format!("j{j}")).collect();
        cfg.limits = cfg
            .joint_names
            .iter()
            .map(|name| {
                JointLimit::new(
                    name.clone(),
                    -std::f32::consts::PI,
                    std::f32::consts::PI,
                    3.0,
                    15.0,
                )
            })
            .collect();
        cfg.home_positions = vec![0.0; cfg.dof];
    }
    let mut owner = SupervisorInner::new(cfg);
    owner.lease_enabled = false;
    owner.rt_executor_owned = true;
    owner.prewarm_rt_buffers();
    assert_eq!(
        owner.rt_workspace_caps().total_slots,
        fixture.expected_slots
    );
    let stamp = owner.current_admission_stamp();
    owner
        .check_admission(stamp)
        .and_then(SupervisorInner::enable_torque)
        .unwrap();
    owner.commanded_positions.copy_from_slice(&fixture.q_in_a);
    owner.measured_positions.copy_from_slice(&fixture.q_in_a);
    owner.target_positions.copy_from_slice(&fixture.q_in_a);
    owner
}

impl<'a> ProductionProbe<'a> {
    pub(super) fn new(
        fixture: &'a Fixture,
        caps: RtWorkspaceCaps,
        eval: &WorkspaceEvaluator<'_>,
        bufs: &mut EvalBufs,
        outside: (&[f64], &[f64]),
        grazing: (&[f64], &[f64]),
    ) -> Self {
        let mut owner = owner(fixture);
        owner.measured_positions[0] += 1e-4;
        let bridge_measured = owner.measured_positions.clone();
        let start = &fixture.q_in_a;
        let zeros = vec![0.0; start.len()];
        let traj = MultiJointQuinticTrajectory::new(start, &zeros, start, &zeros, 0.4).unwrap();
        let bridge_cert = eval
            .certify_quintic_from_measured(
                Some(&bridge_measured),
                &traj,
                owner.workspace_revision,
                owner.safety.epoch_id(),
                "bench",
            )
            .unwrap()
            .with_identity(owner.current_stop_gen(), 0, 0);
        // Keep sweep subdivision out of the lead/fallback timing components.
        // The separate grazing fixture accounts for the permitted sweep overrun.
        let (outside_target, _) =
            reference_step(eval, bufs, &fixture.q_a, &fixture.q_b, outside, 0, 0);
        let (grazing_target, grazing_bisections) = reference_step(
            eval,
            bufs,
            &fixture.q_in_a,
            &fixture.q_in_b,
            grazing,
            1,
            caps.parity_sweep_fks,
        );
        Self {
            fixture,
            owner,
            caps,
            bridge_cert,
            bridge_measured,
            outside_target,
            grazing_target,
            grazing_bisections,
        }
    }

    pub(super) fn count_release(&self) -> (usize, usize) {
        let boot = BootId::fresh();
        let (mut release, mut broker, _, _) =
            ReleaseFixture::new(owner(self.fixture), boot, Capacities::default());
        for _ in 0..4 {
            release.step();
        }
        let snapshot = MotionPlanSnapshot::from_supervisor(&release.core);
        let mut target = self.fixture.q_in_a.clone();
        target[0] += 1e-4;
        let plan = prepare_motion(&snapshot, &MotionRequest::jog(target, Some(0.4), None))
            .expect("prewarm jog certification");
        let now = release.now();
        let ctx = CommitCtx {
            arm: release.core.core.id(),
            boot,
            now,
            stop_generation: release.core.current_stop_gen(),
        };
        let write = |slot: &mut PlanSlot| stage_jog(slot, &plan.slot);
        let request = broker
            .submit(
                ClientId(0),
                1,
                release.core.authority(&ctx),
                now + Duration::from_secs(5),
                Submit::Install(&write),
            )
            .unwrap();
        release.core.measured_positions[0] += 1e-4;
        let (report, allocs, frees) = counted(|| release.step());
        assert!(
            matches!(report.command, Some((id, Ok(_))) if id == request),
            "{}: prewarmed release must install the jog ({report:?})",
            self.fixture.name
        );
        assert!((1..=self.caps.bridge_cells).contains(&release.core.release_cert_cells_used()));
        assert!(release.core.release_fk_evals_used() >= 3);
        (allocs, frees)
    }

    pub(super) fn run(&mut self, input: &mut StepInputs<'_>) -> (usize, usize, [f64; 6]) {
        let fx = self.fixture;
        let caps = self.caps;
        let mut timing = [0.0; 6];
        self.owner.begin_release_cert_budget();
        let start = Instant::now();
        self.owner
            .check_measured_start_bridge_rt(
                Some(&self.bridge_cert),
                CertCurveKind::Quintic,
                &self.bridge_measured,
                &fx.q_in_a,
                &fx.q_in_a,
                None,
                "bench",
            )
            .expect("production bridge must accept the measured start");
        let mut cells = self.owner.release_cert_cells_used();
        assert!((1..=caps.bridge_cells).contains(&cells));
        assert!(self.owner.release_fk_evals_used() >= 3);
        timing[0] = start.elapsed().as_secs_f64() * 1e6;

        for (i, cap) in [caps.lead_cert_cells, caps.fallback_cert_cells]
            .into_iter()
            .enumerate()
        {
            let start = Instant::now();
            let eval = WorkspaceEvaluator::new_with_tcp_in(
                &fx.model, &fx.ws, &fx.cam, [0.0; 3], input.bufs,
            );
            input.min_d.copy_from_slice(input.outside_depths);
            let mut cert = RtCertBudget::for_cells(cap.min(1), caps.total_slots, caps.arm_dof);
            let mut remaining = caps.parity_sweep_fks;
            let before = EvalBufs::rt_fk_eval_count();
            SupervisorInner::test_rt_step_cert_or_sweep(
                &eval,
                &fx.q_a,
                &self.outside_target,
                input.outside_clearance,
                input.min_d,
                &mut remaining,
                caps.parity_sweep_fks,
                &mut cert,
                "bench",
                input.bufs,
            )
            .expect("production lead/fallback check must admit the reference step");
            assert_eq!(
                remaining, caps.parity_sweep_fks,
                "lead/fallback check must leave all bisections for the sweep probe"
            );
            let expected_cell = cap != 0
                && caps.total_slots <= MAX_RT_CERT_SLOTS
                && WorkspaceEvaluator::any_outside(input.outside_depths);
            assert_eq!(cert.cells_used, usize::from(expected_cell));
            cells += cert.cells_used;
            // Evaluator work is published to the release counters when recycled.
            eval.recycle(input.bufs);
            assert_eq!(
                EvalBufs::rt_fk_eval_count() - before,
                1 + caps.parity_sweep_fks - remaining,
                "{}: candidate must evaluate its endpoint once plus its charged bisections",
                fx.name,
            );
            timing[i + 1] = start.elapsed().as_secs_f64() * 1e6;
        }

        let start = Instant::now();
        let eval =
            WorkspaceEvaluator::new_with_tcp_in(&fx.model, &fx.ws, &fx.cam, [0.0; 3], input.bufs);
        input.min_d.copy_from_slice(input.grazing_depths);
        let mut remaining = caps.parity_sweep_fks;
        SupervisorInner::test_rt_step_cert_or_sweep(
            &eval,
            &fx.q_in_a,
            &self.grazing_target,
            input.grazing_clearance,
            input.min_d,
            &mut remaining,
            caps.parity_sweep_fks,
            &mut RtCertBudget::new(0),
            "bench",
            input.bufs,
        )
        .expect("production sweep must admit the reference grazing segment");
        eval.recycle(input.bufs);
        let sweep_used = caps.parity_sweep_fks - remaining;
        assert_eq!(sweep_used, self.grazing_bisections);
        timing[3] = start.elapsed().as_secs_f64() * 1e6;

        let start = Instant::now();
        let eval =
            WorkspaceEvaluator::new_with_tcp_in(&fx.model, &fx.ws, &fx.cam, [0.0; 3], input.bufs);
        for _ in 0..4 {
            eval.eval_into_bufs_rt(&fx.q_a, "bench", input.bufs)
                .unwrap();
        }
        timing[4] = start.elapsed().as_secs_f64() * 1e6;
        let start = Instant::now();
        eval.write_failure_detail_rt(input.failure, input.detail);
        eval.recycle(input.bufs);
        timing[5] = start.elapsed().as_secs_f64() * 1e6;
        self.owner.end_release_cert_budget();
        (cells, sweep_used, timing)
    }
}

/// Select an accepted segment with the desired amount of bisection work.
fn reference_step(
    eval: &WorkspaceEvaluator<'_>,
    bufs: &mut EvalBufs,
    start: &[f32],
    end: &[f32],
    (clearance, depths): (&[f64], &[f64]),
    min_bisections: usize,
    cap: usize,
) -> (Vec<f32>, usize) {
    for fraction in (0..30).map(|i| 0.8_f32.powi(i)).chain([0.0]) {
        let target: Vec<_> = start
            .iter()
            .zip(end)
            .map(|(&a, &b)| a + (b - a) * fraction)
            .collect();
        if target == start && min_bisections != 0 {
            break;
        }
        let mut min_depths = depths.to_vec();
        let mut remaining = cap + 1; // This standalone kernel also counts the endpoint.
        if eval
            .sweep_linear_step_bufs_rt(
                start,
                &target,
                clearance,
                &mut min_depths,
                &mut remaining,
                cap + 1,
                "bench",
                bufs,
            )
            .is_ok()
        {
            let bisections = cap - remaining;
            if bisections >= min_bisections {
                return (target, bisections);
            }
        }
    }
    panic!("expected an admissible reference step with {min_bisections}..={cap} bisections");
}
