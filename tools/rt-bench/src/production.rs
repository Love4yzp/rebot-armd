use super::{counted, Fixture};
use armd::chain::{
    EvalBufs, RtCertBudget, RtWorkspaceCaps, WorkspaceEvaluator, WorkspaceFailureKindRt,
    WorkspaceFailureRt, MAX_RT_CERT_SLOTS,
};
use armd::kinematics::WorkspaceViolationDetail;
use armd::model::{ArmConfig, JointLimit, KinematicsModel};
use armd::rt_core::broker::{BootId, Broker, Capacities, ClientId, RequestId, Submit};
use armd::rt_core::ops::{Checkpoint, CommitCtx, CoreOps, PlanSlot, ReleaseFixture};
use armd::rt_core::requests::motion::{
    prepare_motion, stage_jog, MotionPlanSnapshot, MotionRequest,
};
use armd::SupervisorInner;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

pub(super) struct StepInputs<'a> {
    pub grazing_clearance: &'a [f64],
    pub grazing_depths: &'a [f64],
    pub failure: &'a WorkspaceFailureRt,
    pub bufs: &'a mut EvalBufs,
    pub min_d: &'a mut [f64],
    pub detail: &'a mut WorkspaceViolationDetail,
}

pub(super) struct WorkSample {
    pub cells: usize,
    pub sweep: usize,
    pub reserve: usize,
    pub components: [f64; 6],
}

pub(super) struct ProductionProbe<'a> {
    fixture: &'a Fixture,
    caps: RtWorkspaceCaps,
    outside_start: Vec<f32>,
    outside_targets: [Vec<f32>; 2],
    outside_clearance: Vec<f64>,
    outside_depths: Vec<f64>,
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
        // Keep sweep subdivision out of the lead/fallback timing components.
        // The separate grazing fixture accounts for the permitted sweep overrun.
        let (outside_start, outside_end, outside_clearance, outside_depths) =
            if caps.lead_cert_cells > 0 && !WorkspaceEvaluator::any_outside(outside.1) {
                let mut clearances = eval.alloc_buf();
                let (start, depths) = [0.01, -0.01, 0.04, -0.04, 0.10, -0.10, 0.20, -0.20]
                    .into_iter()
                    .flat_map(|delta| (0..3).map(move |joint| (joint, delta)))
                    .find_map(|(joint, delta)| {
                        let mut start = fixture.q_in_a.clone();
                        start[joint] += delta;
                        eval.eval_into(&start, &mut clearances, "bench").ok()?;
                        let depths = eval.init_min_depths(&clearances);
                        WorkspaceEvaluator::any_outside(depths.as_slice())
                            .then_some((start, depths))
                    })
                    .expect("outside-start lead fixture");
                (
                    start,
                    &fixture.q_in_a,
                    clearances.as_slice().to_vec(),
                    depths.as_slice().to_vec(),
                )
            } else {
                (fixture.q_a.clone(), &fixture.q_b, outside.0.to_vec(), outside.1.to_vec())
            };
        let (outside_target, _) = reference_step(
            eval, bufs, &outside_start, outside_end, (&outside_clearance, &outside_depths), 0, 0, None,
        );
        let (second_target, _) = reference_step(
            eval, bufs, &outside_start, outside_end, (&outside_clearance, &outside_depths),
            0, 0, Some(&outside_target),
        );
        let (grazing_target, grazing_bisections) = reference_step(
            eval,
            bufs,
            &fixture.q_in_a,
            &fixture.q_in_b,
            grazing,
            55,
            caps.parity_sweep_fks,
            None,
        );
        Self {
            fixture,
            caps,
            outside_start,
            outside_targets: [outside_target, second_target],
            outside_clearance,
            outside_depths,
            grazing_target,
            grazing_bisections,
        }
    }

    pub(super) fn run(&mut self, input: &mut StepInputs<'_>) -> WorkSample {
        let fx = self.fixture;
        let caps = self.caps;
        let mut timing = [0.0; 6];
        let start = Instant::now();
        let eval = WorkspaceEvaluator::new_with_tcp_in(
            &fx.model, &fx.ws, &fx.cam, [0.0; 3], input.bufs,
        );
        let mut bridge = RtCertBudget::for_cells(caps.bridge_cells, caps.total_slots, caps.arm_dof);
        // The adversarial bridge can exhaust its cap and refuse. Time all cells it traverses.
        let _ = eval.verify_live_bridge_with_identity_rt(
            &fx.cert, fx.cert_id, &fx.q_a, &fx.q_b, &fx.q_goal, &mut bridge, "bench", input.bufs,
        );
        eval.recycle(input.bufs);
        assert_eq!(bridge.cells_used, caps.bridge_cells, "{} bridge cells", fx.name);
        let mut cells = bridge.cells_used;
        timing[0] = start.elapsed().as_secs_f64() * 1e6;

        for (i, (cap, candidates)) in [(caps.lead_cert_cells, 2), (caps.fallback_cert_cells, 1)]
            .into_iter()
            .enumerate()
        {
            let start = Instant::now();
            let mut cert = RtCertBudget::for_cells(cap, caps.total_slots, caps.arm_dof);
            let mut remaining = caps.parity_sweep_fks;
            let before = EvalBufs::rt_fk_eval_count();
            for target in &self.outside_targets[..candidates] {
                let eval = WorkspaceEvaluator::new_with_tcp_in(
                    &fx.model, &fx.ws, &fx.cam, [0.0; 3], input.bufs,
                );
                input.min_d.copy_from_slice(&self.outside_depths);
                SupervisorInner::test_rt_step_cert_or_sweep(
                    &eval,
                    &self.outside_start,
                    target,
                    &self.outside_clearance,
                    input.min_d,
                    &mut remaining,
                    caps.parity_sweep_fks,
                    &mut cert,
                    "bench",
                    input.bufs,
                )
                .expect("production lead/fallback check must admit the reference step");
                eval.recycle(input.bufs);
            }
            assert_eq!(remaining, caps.parity_sweep_fks);
            let expected_cells = if caps.total_slots <= MAX_RT_CERT_SLOTS
                && WorkspaceEvaluator::any_outside(&self.outside_depths)
            {
                cap.min(candidates)
            } else {
                0
            };
            assert_eq!(cert.cells_used, expected_cells, "{} candidate cells", fx.name);
            cells += cert.cells_used;
            assert_eq!(
                EvalBufs::rt_fk_eval_count() - before,
                candidates + caps.parity_sweep_fks - remaining,
                "{}: each candidate must evaluate its endpoint once plus its charged bisections",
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
        let eval = WorkspaceEvaluator::new_with_tcp_in(
            &fx.model, &fx.ws, &fx.cam, [0.0; 3], input.bufs,
        );
        input.min_d.copy_from_slice(input.grazing_depths);
        let mut reserve = caps.fallback_sweep_fks;
        let failure = SupervisorInner::test_rt_step_cert_or_sweep(
            &eval,
            &fx.q_in_a,
            &self.grazing_target,
            input.grazing_clearance,
            input.min_d,
            &mut reserve,
            caps.parity_sweep_fks,
            &mut RtCertBudget::new(0),
            "bench",
            input.bufs,
        )
        .expect_err("braking reserve alone must exhaust on the grazing fixture");
        assert!(matches!(failure.kind, WorkspaceFailureKindRt::BudgetExceeded { .. }));
        assert_eq!(reserve, 0);
        eval.recycle(input.bufs);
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
        WorkSample {
            cells,
            sweep: sweep_used,
            reserve: caps.fallback_sweep_fks - reserve,
            components: timing,
        }
    }
}

pub(super) struct PreparedRelease {
    release: ReleaseFixture<SupervisorInner>,
    _broker: Broker<PlanSlot>,
    request: RequestId,
    output: Arc<AtomicBool>,
}

impl PreparedRelease {
    pub(super) fn new(fixture: &Fixture) -> Self {
        let boot = BootId::fresh();
        let (mut release, mut broker, _, _) =
            ReleaseFixture::new(owner(fixture), boot, Capacities { commands: 1, plans: 1, replies: 2 });
        for _ in 0..4 {
            release.step();
        }
        let snapshot = MotionPlanSnapshot::from_supervisor(&release.core);
        let mut target = fixture.q_in_a.clone();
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
        // Use the deterministic release fixture's output checkpoint to exercise the
        // calibrated kernel workload inside the measured production release.
        let output = Arc::new(AtomicBool::new(false));
        let checkpoint = output.clone();
        release.on_checkpoint(move |point| {
            if point == Checkpoint::BeforeOutput {
                checkpoint.store(true, Ordering::Relaxed);
            }
        });
        Self { release, _broker: broker, request, output }
    }

    pub(super) fn sample(
        &mut self,
        fixture_name: &str,
        caps: RtWorkspaceCaps,
        fifo: bool,
        work: impl FnOnce() -> WorkSample,
    ) -> (f64, WorkSample, usize, usize) {
        let Self { release, request, output, .. } = self;
        let clock = release.clock().clone();
        let mut work = Some(work);
        let mut measured_work = None;
        let priority = fifo.then(ReleasePriority::raise);
        let ((report, elapsed_us), allocs, frees) = counted(|| {
            let start = Instant::now();
            let report = release.step_with_clock(|| {
                if output.swap(false, Ordering::Relaxed) {
                    measured_work = Some(work.take().expect("one output checkpoint")());
                }
                clock.now()
            });
            (report, start.elapsed().as_secs_f64() * 1e6)
        });
        drop(priority);
        assert!(
            matches!(report.command, Some((id, Ok(_))) if id == *request),
            "{}: prewarmed release must install the jog ({report:?})",
            fixture_name
        );
        assert!((1..=caps.bridge_cells).contains(&release.core.release_cert_cells_used()));
        assert!(release.core.release_fk_evals_used() >= 3);
        (elapsed_us, measured_work.expect("output workload ran"), allocs, frees)
    }
}

#[cfg(target_os = "linux")]
struct ReleasePriority {
    policy: libc::c_int,
    param: libc::sched_param,
}

#[cfg(target_os = "linux")]
impl ReleasePriority {
    fn raise() -> Self {
        // SAFETY: pthread_self identifies the calling thread and sched_param's integer
        // fields, including musl's extensions, can be zero-initialized.
        unsafe {
            let thread = libc::pthread_self();
            let mut policy = 0;
            let mut param: libc::sched_param = std::mem::zeroed();
            let rc = libc::pthread_getschedparam(thread, &mut policy, &mut param);
            if rc != 0 {
                panic!("read scheduler: {}", std::io::Error::from_raw_os_error(rc));
            }
            let mut fifo: libc::sched_param = std::mem::zeroed();
            fifo.sched_priority = 79;
            let rc = libc::pthread_setschedparam(thread, libc::SCHED_FIFO, &fifo);
            if rc != 0 {
                panic!("enable FIFO for benchmark release: {}", std::io::Error::from_raw_os_error(rc));
            }
            Self { policy, param }
        }
    }
}

#[cfg(target_os = "linux")]
impl Drop for ReleasePriority {
    fn drop(&mut self) {
        // SAFETY: this scoped guard restores the calling thread with its saved parameters.
        let rc = unsafe { libc::pthread_setschedparam(libc::pthread_self(), self.policy, &self.param) };
        if rc != 0 {
            eprintln!("restore benchmark scheduler: {}", std::io::Error::from_raw_os_error(rc));
            std::process::exit(1);
        }
    }
}

#[cfg(not(target_os = "linux"))]
struct ReleasePriority;

#[cfg(not(target_os = "linux"))]
impl ReleasePriority {
    fn raise() -> Self {
        panic!("--rt-fifo requires Linux");
    }
}

/// Select an accepted segment with the desired amount of bisection work.
#[allow(clippy::too_many_arguments)]
fn reference_step(
    eval: &WorkspaceEvaluator<'_>,
    bufs: &mut EvalBufs,
    start: &[f32],
    end: &[f32],
    (clearance, depths): (&[f64], &[f64]),
    min_bisections: usize,
    cap: usize,
    skip: Option<&[f32]>,
) -> (Vec<f32>, usize) {
    for fraction in (0..64).map(|i| 0.8_f32.powi(i)).chain([0.0]) {
        let target: Vec<_> = start
            .iter()
            .zip(end)
            .map(|(&a, &b)| a + (b - a) * fraction)
            .collect();
        if target == start && min_bisections != 0 {
            break;
        }
        if skip == Some(target.as_slice()) {
            continue;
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
