//! Standalone RT workspace budget benchmark for SG2002 and host (V5 / Fable §5).
//!
//! Emits one JSON object per line covering:
//! - Unit costs on shipped B601-DM `K=0` (119×6), `K=1` (135×6), `K=4` (183×6), and `256×8`:
//!   `point_eval`, `sweep_1fk`, `cert_1cell`, `detail_write`, `bridge_same_pose`, `bridge_distinct`.
//! - Composite production checks and an allocation-counted release (bridge + lead/fallback
//!   certificate or sweep + a successful grazing sweep + 4 point evals + failure detail) on `min_14x6`, `K=0 (119×6)`,
//!   `K=1 (135×6)`, `K=4 (183×6)`, and `256×8`, reporting both total and non-sweep percentiles
//!   plus per-component `p50`/`p99` and wake lateness when paced (`--period-ms 20`).
//! - `production_release` on the three shipped sizes drives one supervisor install and
//!   tracking/braking release with in-process feedback. Component timings use release checkpoints,
//!   and non-sweep timing includes the endpoint FK and the first interval check.
//! - `production_release_keepout` exercises the box sweep budget at the same three slot counts.
//!   At 119 slots the benchmark adds one box and removes two point geometries to keep the
//!   slot count. At 135 and 183 slots it moves the first shipped box into the grazing position.
//! - `sweep_cap_trial` is opt-in and measures the production sweep kernel with lower, bench-only
//!   caps. For 12 shared bisections with shipped 7/6/6 reserves, use
//!   `--case sweep_cap_trial --shared-sweep-cap 12`.
//!
//! Verifies `(0, 0)` RT heap allocations/frees per case via a global counting allocator.

mod faithful;
mod pacing;
mod production;
mod release_case;
mod sweep_trial;

use pacing::{pace_next, ReleasePriority};

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::Arc;
use std::time::{Duration, Instant};

use armd::chain::{
    ArmModel, CertCurveKind, CertIdentity, ChainJointSpec, ChainSpec, EvalBufs, KinematicChain,
    ReturnCertificate, RtCertBudget, RtWorkspaceCaps, WorkspaceEvaluator,
};
use armd::kinematics::WorkspaceViolationDetail;
use armd::model::{ArmConfig, CameraMount, JointLimit, KeepoutBox, LinkCapsule, WorkspacePolicy};
use armd::trajectory::TrajectoryPlanner;
use serde::Serialize;

thread_local! {
    static WATCH: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
    static FREES: Cell<usize> = const { Cell::new(0) };
}

struct CountingAlloc;

#[inline]
fn bump(c: &'static std::thread::LocalKey<Cell<usize>>) {
    if WATCH.try_with(Cell::get).unwrap_or(false) {
        let _ = c.try_with(|n| n.set(n.get() + 1));
    }
}

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        bump(&ALLOCS);
        unsafe { System.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        bump(&ALLOCS);
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        bump(&FREES);
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        bump(&ALLOCS);
        bump(&FREES);
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: CountingAlloc = CountingAlloc;

fn counted<T>(f: impl FnOnce() -> T) -> (T, usize, usize) {
    ALLOCS.with(|c| c.set(0));
    FREES.with(|c| c.set(0));
    WATCH.with(|w| w.set(true));
    let out = f();
    WATCH.with(|w| w.set(false));
    (out, ALLOCS.with(Cell::get), FREES.with(Cell::get))
}

#[derive(Serialize)]
struct StatsUs {
    min_us: f64,
    p50_us: f64,
    p95_us: f64,
    p99_us: f64,
    max_us: f64,
}

fn summarize(samples: &mut [f64]) -> StatsUs {
    samples.sort_by(|a, b| a.total_cmp(b));
    let n = samples.len().max(1);
    StatsUs {
        min_us: round1(samples[0]),
        p50_us: round1(samples[n / 2]),
        p95_us: round1(samples[(n * 95) / 100]),
        p99_us: round1(samples[(n * 99) / 100]),
        max_us: round1(samples[n - 1]),
    }
}

#[inline]
fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

#[derive(Serialize)]
struct ComponentBreakdownUs {
    bridge_us: f64,
    lead_cert_us: f64,
    fallback_cert_us: f64,
    parity_sweep_us: f64,
    point_evals_us: f64,
    detail_write_us: f64,
}

#[derive(Serialize)]
struct BenchRecord {
    kind: &'static str,
    fixture: String,
    case: String,
    slots: usize,
    dof: usize,
    iters: usize,
    period_ms: u64,
    allocs: usize,
    frees: usize,
    cert_cells_cap: usize,
    cert_cells_used: usize,
    sweep_fks_cap: usize,
    sweep_fks_used: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    fallback_reserve_fks: Option<usize>,
    #[serde(flatten)]
    stats: StatsUs,
    #[serde(skip_serializing_if = "Option::is_none")]
    non_sweep: Option<StatsUs>,
    #[serde(skip_serializing_if = "Option::is_none")]
    wake_late: Option<StatsUs>,
    #[serde(skip_serializing_if = "Option::is_none")]
    components_p50_us: Option<ComponentBreakdownUs>,
    #[serde(skip_serializing_if = "Option::is_none")]
    components_p99_us: Option<ComponentBreakdownUs>,
}

struct Cli {
    iters: usize,
    warmup: usize,
    period_ms: u64,
    rt_fifo: bool,
    rt_prio: u32,
    case_filter: Option<String>,
    trial: sweep_trial::Overrides,
}

fn parse_cli() -> Cli {
    let mut cli = Cli {
        iters: 200,
        warmup: 20,
        period_ms: 0,
        rt_fifo: false,
        rt_prio: 70,
        case_filter: None,
        trial: sweep_trial::Overrides::default(),
    };
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--iters" => {
                cli.iters = args
                    .next()
                    .and_then(|s| s.parse().ok())
                    .filter(|&n| n > 0)
                    .expect("--iters requires a positive integer");
            }
            "--warmup" => {
                cli.warmup = args
                    .next()
                    .and_then(|s| s.parse().ok())
                    .expect("--warmup requires a non-negative integer");
            }
            "--period-ms" => {
                cli.period_ms = args
                    .next()
                    .and_then(|s| s.parse().ok())
                    .expect("--period-ms requires a non-negative integer");
            }
            "--rt-fifo" => cli.rt_fifo = true,
            "--rt-prio" => {
                cli.rt_prio = args
                    .next()
                    .and_then(|s| s.parse().ok())
                    .filter(|n| (1..79).contains(n))
                    .expect("--rt-prio requires an integer from 1 to 78");
            }
            "--shared-sweep-cap" => cli.trial.shared = Some(parse_budget(&mut args, &arg)),
            "--braking-reserve" => cli.trial.reserve = Some(parse_budget(&mut args, &arg)),
            "--quick" => {
                cli.iters = 30;
                cli.warmup = 5;
                cli.period_ms = 0;
            }
            "--case" => {
                cli.case_filter = Some(args.next().expect("--case requires a substring"));
            }
            "--help" | "-h" => {
                eprintln!(
                    "Usage: rt-bench [--iters N] [--warmup N] [--period-ms MS] [--quick] [--rt-fifo] [--rt-prio N] [--case SUBSTR] [--shared-sweep-cap N] [--braking-reserve N]"
                );
                eprintln!("FIFO priority defaults to 70 and accepts 1 through 78.");
                eprintln!("Sweep overrides enable sweep_cap_trial. Omitted values use the shipped per-size caps.");
                std::process::exit(0);
            }
            other => {
                eprintln!("unknown argument: {other}");
                std::process::exit(2);
            }
        }
    }
    assert!(!cli.rt_fifo || cli.period_ms > 0, "--rt-fifo requires --period-ms > 0");
    cli
}

fn parse_budget(args: &mut impl Iterator<Item = String>, flag: &str) -> usize {
    args.next()
        .and_then(|s| s.parse().ok())
        .filter(|&n| n > 0)
        .unwrap_or_else(|| panic!("{flag} requires a positive integer"))
}

fn build_8dof_arm() -> (ArmModel, ChainSpec) {
    let mut xml = String::from(r#"<robot name="rtbench8"><link name="base_link"/>"#);
    let axes = [
        "0 0 1", "0 1 0", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "0 0 1", "0 1 0",
    ];
    let xyzs = [
        "0 0 0.08",
        "0 0 0.06",
        "0.12 0 0.02",
        "0.10 0 0.01",
        "0.08 0 0",
        "0.06 0 0",
        "0.05 0 0",
        "0.04 0 0",
    ];
    let mut spec_joints = Vec::with_capacity(8);
    for j in 0..8 {
        let parent = if j == 0 {
            "base_link".to_string()
        } else {
            format!("link_{j}")
        };
        let child = format!("link_{}", j + 1);
        let jname = format!("j{}", j + 1);
        xml.push_str(&format!(
            r#"<link name="{child}"/><joint name="{jname}" type="revolute"><parent link="{parent}"/><child link="{child}"/><origin xyz="{}" rpy="0 0 0"/><axis xyz="{}"/><limit lower="-3.14" upper="3.14" effort="10" velocity="3"/></joint>"#,
            xyzs[j], axes[j]
        ));
        spec_joints.push(ChainJointSpec {
            urdf_joint: jname,
            sign: 1.0,
            offset_rad: 0.0,
        });
    }
    xml.push_str("</robot>");
    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: "link_8".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: spec_joints,
    };
    let chain = KinematicChain::from_urdf_str(&xml, &spec).expect("valid 8-DOF benchmark URDF");
    (ArmModel::Chain(Arc::new(chain)), spec)
}

struct Fixture {
    name: &'static str,
    model: ArmModel,
    chain_spec: Option<ChainSpec>,
    ws: WorkspacePolicy,
    cam: CameraMount,
    q_a: Vec<f32>,
    q_b: Vec<f32>,
    q_goal: Vec<f32>,
    q_in_a: Vec<f32>,
    q_in_b: Vec<f32>,
    cert: ReturnCertificate,
    cert_id: CertIdentity,
    expected_slots: usize,
    expected_dof: usize,
    run_units: bool,
}

fn max_z_and_reach_at(model: &ArmModel, ws: &WorkspacePolicy, cam: &CameraMount, q: &[f32]) -> (f64, f64) {
    let mut probe = ws.clone();
    probe.floor_z_m = -2.0;
    probe.box_min_m = [-2.0; 3];
    probe.box_max_m = [2.0; 3];
    probe.keepout_boxes.clear();
    let ev = WorkspaceEvaluator::new_with_tcp(model, &probe, cam, [0.0; 3]);
    let mut c = ev.alloc_buf();
    ev.eval_into(q, &mut c, "probe").unwrap();
    let dof = model.arm_dof();
    let unit = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    // Fixed capsules have zeroed clearance slots, so their +Z slots are not heights.
    let mut best = (f64::NEG_INFINITY, 0.0);
    for gi in 0..ev.num_geoms {
        let reach = ev.geom_bound(gi, &unit[..dof], dof);
        let z = 2.0 - c.as_slice()[gi * ev.slots_per_geom + 6];
        if reach > 0.0 && z > best.0 {
            best = (z, reach);
        }
    }
    assert!(best.1 > 0.10, "grazing top geometry must have J1 reach > 0.10 m, got {}", best.1);
    best
}

fn pick_reach_grazing_pose(
    model: &ArmModel,
    ws: &WorkspacePolicy,
    cam: &CameraMount,
    q_ref: &[f32],
    j0: f32,
) -> (Vec<f32>, f64, f64) {
    let mut probe = ws.clone();
    probe.floor_z_m = -2.0;
    probe.box_min_m = [-2.0; 3];
    probe.box_max_m = [2.0; 3];
    probe.max_reach_m = Some(2.0);
    probe.keepout_boxes.clear();
    let ev = WorkspaceEvaluator::new_with_tcp(model, &probe, cam, [0.0; 3]);
    let reach_slot = ev.num_geoms * ev.slots_per_geom;
    let mut c = ev.alloc_buf();
    ev.eval_into(q_ref, &mut c, "probe").unwrap();
    let r_ref = 2.0 - c.as_slice()[reach_slot];
    let mut best = (r_ref, q_ref.to_vec());
    for &(dj1, dj2) in &[(0.0f32, 0.20f32), (0.0, -0.20), (0.20, 0.20), (-0.20, 0.20), (0.20, -0.20), (-0.20, -0.20)] {
        let mut q = q_ref.to_vec();
        q[0] = j0;
        q[1] += dj1;
        q[2] += dj2;
        if ev.eval_into(&q, &mut c, "probe").is_err() {
            continue;
        }
        let md = ev.init_min_depths(&c);
        if WorkspaceEvaluator::any_outside(md.as_slice()) {
            continue;
        }
        let r = 2.0 - c.as_slice()[reach_slot];
        if r > best.0 {
            best = (r, q);
        }
    }
    assert!(
        best.0 > r_ref + 0.015,
        "reach grazing pose must extend beyond q_ref ({:.4} vs {:.4})",
        best.0,
        r_ref
    );
    (best.1, best.0, ev.end_reach[0])
}

fn prepare_cert_for_fixture(
    model: &ArmModel,
    ws: &WorkspacePolicy,
    cam: &CameraMount,
    q_start: &[f32],
    q_goal_init: &[f32],
    limits: &[JointLimit],
) -> (Vec<f32>, ReturnCertificate, CertIdentity) {
    let zeros = vec![0.0f32; q_start.len()];
    let eval = WorkspaceEvaluator::new_with_tcp(model, ws, cam, [0.0; 3]);
    let mut candidates: Vec<Vec<f32>> = vec![q_goal_init.to_vec()];
    for j in 0..model.arm_dof().min(3) {
        for &delta in &[0.25f32, -0.25, 0.45, -0.45] {
            let mut c = q_start.to_vec();
            c[j] += delta;
            candidates.push(c);
        }
    }
    let (q_goal, cert) = candidates
        .into_iter()
        .find_map(|qg| {
            let t = TrajectoryPlanner::plan(q_start, &zeros, &qg, &zeros, Some(0.4), limits).ok()?;
            let c = eval.certify_quintic_from_measured(None, &t, 1, 1, "bench_prep").ok()?;
            Some((qg, c.with_identity(1, 0, 0)))
        })
        .expect("benchmark off-thread cert");
    let id = CertIdentity {
        curve: CertCurveKind::Quintic,
        workspace_revision: 1,
        authority_epoch: 1,
        stop_generation: 1,
        parent_id: 0,
        child_seq: 0,
        dof: q_start.len(),
    };
    (q_goal, cert, id)
}

fn extreme_x_at(model: &ArmModel, ws: &WorkspacePolicy, cam: &CameraMount, q: &[f32]) -> (f64, f64) {
    let mut probe = ws.clone();
    probe.floor_z_m = -2.0;
    probe.box_min_m = [-2.0; 3];
    probe.box_max_m = [2.0; 3];
    probe.keepout_boxes.clear();
    let ev = WorkspaceEvaluator::new_with_tcp(model, &probe, cam, [0.0; 3]);
    let mut c = ev.alloc_buf();
    ev.eval_into(q, &mut c, "probe").unwrap();
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    for gi in 0..ev.num_geoms {
        let base = gi * ev.slots_per_geom;
        min_x = min_x.min(-2.0 + c.as_slice()[base + 1]);
        max_x = max_x.max(2.0 - c.as_slice()[base + 4]);
    }
    (min_x, max_x)
}

fn build_shipped_fixture(name: &'static str, k_boxes: usize, expected_slots: usize) -> Fixture {
    let mut cfg = ArmConfig::rebot_dm();
    let mut q_a: Vec<f32> = vec![0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];
    let mut q_b = q_a.clone();
    if k_boxes == 0 {
        // With 0 keepout boxes: sweep J1 from -0.02 -> +0.48 across the J1=0 |x|-extremum.
        // Peak deepening at J1=0 is ~0.07 mm (<< 1 mm tol), q_b retreats ~40 mm inward, and both
        // [0, 1] and [0, 0.5] straddle J1=0 so interval FK stays unresolved for >= 2 full cells!
        q_a[0] = -0.02;
        q_b[0] = 0.48;
    } else {
        q_b[0] += 0.08;
        q_b[1] -= 0.04;
        q_b[2] += 0.03;
    }
    let q_goal: Vec<f32> = q_a.iter().zip(&q_b).map(|(&a, &b)| b + 0.5 * (b - a)).collect();
    let q_mid: Vec<f32> = q_a.iter().zip(&q_b).map(|(a, b)| 0.5 * (a + b)).collect();
    let p_a = cfg.arm_model.fk_f32(&q_a).unwrap().p;
    let p_mid = cfg.arm_model.fk_f32(&q_mid).unwrap().p;
    let p_b = cfg.arm_model.fk_f32(&q_b).unwrap().p;

    let ws = cfg.workspace.as_mut().unwrap();
    ws.floor_z_m = -2.0;
    ws.box_min_m = [-2.0, -2.0, -2.0];
    ws.box_max_m = [2.0, 2.0, 2.0];
    ws.keepout_boxes.clear();

    if k_boxes == 0 {
        let (min_x_a, max_x_a) = extreme_x_at(&cfg.arm_model, ws, &cfg.camera_mount, &q_a);
        if p_a[0] >= 0.0 {
            ws.box_max_m[0] = (max_x_a - 0.004) as f32;
        } else {
            ws.box_min_m[0] = (min_x_a + 0.004) as f32;
        }
    }

    let (q_in_a, r_in, reach_j1) =
        pick_reach_grazing_pose(&cfg.arm_model, ws, &cfg.camera_mount, &q_a, if k_boxes == 0 { -2.4 } else { -1.6 });
    let mut q_in_b = q_in_a.clone();
    q_in_b[0] = q_in_a[0] + (0.42 / reach_j1) as f32;
    ws.max_reach_m = Some((r_in + 0.0002) as f32);

    if k_boxes > 0 {
        let (dx, dy) = (p_b[0] - p_a[0], p_b[1] - p_a[1]);
        let sx = (dx.abs() * 0.65).max(0.015);
        let sy = (dy.abs() * 0.65).max(0.015);
        let x_lo = if dx > 0.0 { p_mid[0] - sx } else { p_mid[0] };
        let x_hi = if dx > 0.0 { p_mid[0] } else { p_mid[0] + sx };
        let y_lo = if dy > 0.0 { p_mid[1] - sy } else { p_mid[1] };
        let y_hi = if dy > 0.0 { p_mid[1] } else { p_mid[1] + sy };
        let z_lo = p_a[2].min(p_mid[2]) - 0.015;
        let z_hi = p_a[2].max(p_mid[2]) + 0.015;
        ws.keepout_boxes.push(KeepoutBox {
            name: "corner_unresolved".into(),
            min_m: [x_lo as f32, y_lo as f32, z_lo as f32],
            max_m: [x_hi as f32, y_hi as f32, z_hi as f32],
        });
        for bi in 1..k_boxes {
            let b = 2.0 + (bi as f32) * 0.15;
            ws.keepout_boxes.push(KeepoutBox {
                name: format!("far_ko_{bi}"),
                min_m: [b, b, b],
                max_m: [b + 0.05, b + 0.05, b + 0.05],
            });
        }
    }

    let ws_val = ws.clone();
    let (q_goal, cert, cert_id) =
        prepare_cert_for_fixture(&cfg.arm_model, &ws_val, &cfg.camera_mount, &q_b, &q_goal, &cfg.limits);
    Fixture {
        name,
        model: cfg.arm_model,
        chain_spec: None,
        ws: ws_val,
        cam: cfg.camera_mount,
        q_a,
        q_b,
        q_goal,
        q_in_a,
        q_in_b,
        cert,
        cert_id,
        expected_slots,
        expected_dof: 6,
        run_units: true,
    }
}

fn build_min_14x6_fixture() -> Fixture {
    let cfg = ArmConfig::rebot_dm();
    let q_a: Vec<f32> = vec![-0.02, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];
    let mut q_b = q_a.clone();
    q_b[0] = 0.48;
    let q_goal: Vec<f32> = q_a.iter().zip(&q_b).map(|(&a, &b)| b + 0.5 * (b - a)).collect();

    let cam = CameraMount::default();
    let mut ws = WorkspacePolicy {
        floor_z_m: -2.0,
        box_min_m: [-2.0, -2.0, -2.0],
        box_max_m: [2.0, 2.0, 2.0],
        max_reach_m: None,
        check_points_end_m: vec![[0.0; 3]],
        keepout_boxes: Vec::new(),
        link_capsules: Vec::new(),
        self_collision_enabled: false,
        self_collision_min_clearance_m: 0.0,
        self_collision_pairs: Vec::new(),
    };
    let p_a = cfg.arm_model.fk_f32(&q_a).unwrap().p;
    let (min_x_a, max_x_a) = extreme_x_at(&cfg.arm_model, &ws, &cam, &q_a);
    if p_a[0] >= 0.0 {
        ws.box_max_m[0] = (max_x_a - 0.004) as f32;
    } else {
        ws.box_min_m[0] = (min_x_a + 0.004) as f32;
    }
    let mut q_in_a = q_a.clone();
    q_in_a[0] = -2.4;
    q_in_a[1] += 0.15;
    let (max_z_in, reach_j1) = max_z_and_reach_at(&cfg.arm_model, &ws, &cam, &q_in_a);
    let mut q_in_b = q_in_a.clone();
    q_in_b[0] = q_in_a[0] + (0.42 / reach_j1) as f32;
    ws.box_max_m[2] = (max_z_in + 0.0002) as f32;

    let (q_goal, cert, cert_id) =
        prepare_cert_for_fixture(&cfg.arm_model, &ws, &cam, &q_b, &q_goal, &cfg.limits);
    Fixture {
        name: "min_14x6",
        model: cfg.arm_model,
        chain_spec: None,
        ws,
        cam,
        q_a,
        q_b,
        q_goal,
        q_in_a,
        q_in_b,
        cert,
        cert_id,
        expected_slots: 14,
        expected_dof: 6,
        run_units: false,
    }
}

fn build_256x8_fixture() -> Fixture {
    let (model, spec) = build_8dof_arm();
    let q_a: Vec<f32> = vec![0.10, -0.40, 0.50, -0.30, 0.20, -0.25, 0.15, -0.10];
    let mut q_b = q_a.clone();
    q_b[0] += 0.08;
    q_b[1] -= 0.04;
    q_b[2] += 0.03;
    q_b[3] -= 0.02;
    q_b[4] += 0.02;
    q_b[5] -= 0.02;
    q_b[6] += 0.02;
    q_b[7] -= 0.02;
    let q_goal: Vec<f32> = q_a.iter().zip(&q_b).map(|(&a, &b)| b + 0.5 * (b - a)).collect();
    let q_mid: Vec<f32> = q_a.iter().zip(&q_b).map(|(a, b)| 0.5 * (a + b)).collect();
    let p_a = model.fk_f32(&q_a).unwrap().p;
    let p_mid = model.fk_f32(&q_mid).unwrap().p;
    let p_b = model.fk_f32(&q_b).unwrap().p;
    let (dx, dy) = (p_b[0] - p_a[0], p_b[1] - p_a[1]);
    let sx = (dx.abs() * 0.65).max(0.015);
    let sy = (dy.abs() * 0.65).max(0.015);
    let x_lo = if dx > 0.0 { p_mid[0] - sx } else { p_mid[0] };
    let x_hi = if dx > 0.0 { p_mid[0] } else { p_mid[0] + sx };
    let y_lo = if dy > 0.0 { p_mid[1] - sy } else { p_mid[1] };
    let y_hi = if dy > 0.0 { p_mid[1] } else { p_mid[1] + sy };
    let z_lo = p_a[2].min(p_mid[2]) - 0.015;
    let z_hi = p_a[2].max(p_mid[2]) + 0.015;

    let mut q_in_a = q_a.clone();
    let z_p = { let mut qp = q_a.clone(); qp[1] += 0.20; model.fk_f32(&qp).unwrap().p[2] };
    let z_m = { let mut qm = q_a.clone(); qm[1] -= 0.20; model.fk_f32(&qm).unwrap().p[2] };
    q_in_a[1] += if z_p > z_m { 0.20 } else { -0.20 };
    q_in_a[0] = -1.6;

    let check_pts: Vec<[f32; 3]> = (1..=7).map(|i| [(i as f32) * 0.002, 0.0, 0.0]).collect();
    let capsules: Vec<LinkCapsule> = (1..=8)
        .map(|i| LinkCapsule {
            id: format!("cap_{i}"),
            frame: format!("link_{i}"),
            a_m: [0.0; 3],
            b_m: [0.02, 0.0, 0.0],
            radius_m: 0.010,
        })
        .collect();
    let cam = CameraMount::default();
    let probe_ws = WorkspacePolicy {
        floor_z_m: -2.0,
        box_min_m: [-2.0; 3],
        box_max_m: [2.0; 3],
        max_reach_m: None,
        check_points_end_m: check_pts.clone(),
        keepout_boxes: Vec::new(),
        link_capsules: capsules.clone(),
        self_collision_enabled: false,
        self_collision_min_clearance_m: 0.0,
        self_collision_pairs: Vec::new(),
    };
    let (max_z_in, reach_j1) = max_z_and_reach_at(&model, &probe_ws, &cam, &q_in_a);
    let mut q_in_b = q_in_a.clone();
    q_in_b[0] = q_in_a[0] + (0.42 / reach_j1) as f32;

    let mut keepouts = Vec::with_capacity(9);
    keepouts.push(KeepoutBox {
        name: "corner_unresolved".into(),
        min_m: [x_lo as f32, y_lo as f32, z_lo as f32],
        max_m: [x_hi as f32, y_hi as f32, z_hi as f32],
    });
    for bi in 1..9 {
        let b = 2.0 + (bi as f32) * 0.2;
        keepouts.push(KeepoutBox {
            name: format!("far_ko_{bi}"),
            min_m: [b, b, b],
            max_m: [b + 0.1, b + 0.1, b + 0.1],
        });
    }
    let ws = WorkspacePolicy {
        floor_z_m: -2.0,
        box_min_m: [-2.0; 3],
        box_max_m: [2.0, 2.0, (max_z_in + 0.0002) as f32],
        max_reach_m: None,
        check_points_end_m: check_pts,
        keepout_boxes: keepouts,
        link_capsules: capsules,
        self_collision_enabled: false,
        self_collision_min_clearance_m: 0.0,
        self_collision_pairs: Vec::new(),
    };
    let limits: Vec<JointLimit> = (1..=8)
        .map(|i| JointLimit::new(format!("j{i}"), -std::f32::consts::PI, std::f32::consts::PI, 3.0, 15.0))
        .collect();
    let (q_goal, cert, cert_id) = prepare_cert_for_fixture(&model, &ws, &cam, &q_b, &q_goal, &limits);
    Fixture {
        name: "max_256x8",
        model,
        chain_spec: Some(spec),
        ws,
        cam,
        q_a,
        q_b,
        q_goal,
        q_in_a,
        q_in_b,
        cert,
        cert_id,
        expected_slots: 256,
        expected_dof: 8,
        run_units: true,
    }
}

impl Fixture {
    fn is_shipped(&self) -> bool {
        matches!(self.expected_slots, 119 | 135 | 183)
    }
}

fn emit(rec: &BenchRecord) {
    println!("{}", serde_json::to_string(rec).expect("json serialize"));
}

fn should_run(cli: &Cli, fixture: &str, case: &str) -> bool {
    match &cli.case_filter {
        None => true,
        Some(f) => fixture.contains(f) || case.contains(f),
    }
}

fn run_fixture(cli: &Cli, fx: &Fixture) -> bool {
    let mut ok = true;
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&fx.model, &fx.ws, &fx.cam, [0.0; 3]);
    let eval = WorkspaceEvaluator::new_with_tcp_in(&fx.model, &fx.ws, &fx.cam, [0.0; 3], &mut bufs);
    assert_eq!(eval.total_slots, fx.expected_slots, "{}: slot mismatch", fx.name);
    let n = eval.total_slots;
    let dof = fx.model.arm_dof();
    assert_eq!(dof, fx.expected_dof, "{}: dof mismatch", fx.name);
    let caps = RtWorkspaceCaps::derive(n, dof);

    let mut c0_buf = eval.alloc_buf();
    eval.eval_into(&fx.q_a, &mut c0_buf, "bench").unwrap();
    let md_buf = eval.init_min_depths(&c0_buf);
    let c0_init: Vec<f64> = c0_buf.as_slice()[..n].to_vec();
    let md_init: Vec<f64> = md_buf.as_slice()[..n].to_vec();

    let mut c_in_buf = eval.alloc_buf();
    eval.eval_into(&fx.q_in_a, &mut c_in_buf, "bench_in").unwrap();
    let md_in_buf = eval.init_min_depths(&c_in_buf);
    assert!(
        !WorkspaceEvaluator::any_outside(md_in_buf.as_slice()),
        "{}: inside-start pose must be clear",
        fx.name
    );
    let c_in_init: Vec<f64> = c_in_buf.as_slice()[..n].to_vec();
    let md_in_init: Vec<f64> = md_in_buf.as_slice()[..n].to_vec();

    let mut min_d = md_init.clone();
    let mut detail = WorkspaceViolationDetail::preallocated_rt();
    let sample_err = {
        min_d.copy_from_slice(&md_init);
        let mut b = RtCertBudget::for_cells(1, n, dof);
        match eval.certify_linear_step_rt(&fx.q_a, &fx.q_b, 0, &c0_init, &mut min_d, &mut b, "bench", &mut bufs) {
            Err(e) => e,
            Ok(()) => {
                min_d.copy_from_slice(&md_in_init);
                let mut rem = 1usize;
                eval.sweep_linear_step_bufs_rt(&fx.q_in_a, &fx.q_in_b, &c_in_init, &mut min_d, &mut rem, 1, "bench", &mut bufs)
                    .expect_err("1-FK grazing sweep must exhaust budget")
            }
        }
    };

    if fx.run_units {
        // 1. unit_point_eval
        if should_run(cli, fx.name, "unit_point_eval") {
            let ((), allocs, frees) = counted(|| {
                eval.eval_into_bufs_rt(&fx.q_a, "bench", &mut bufs).unwrap();
            });
            ok &= allocs == 0 && frees == 0;
            for _ in 0..cli.warmup {
                let _ = eval.eval_into_bufs_rt(&fx.q_a, "bench", &mut bufs);
            }
            let mut times = Vec::with_capacity(cli.iters);
            for _ in 0..cli.iters {
                let t0 = Instant::now();
                let _ = eval.eval_into_bufs_rt(&fx.q_a, "bench", &mut bufs);
                times.push(t0.elapsed().as_secs_f64() * 1e6);
            }
            emit(&BenchRecord {
                kind: "unit",
                fixture: fx.name.into(),
                case: "unit_point_eval".into(),
                slots: n,
                dof,
                iters: cli.iters,
                period_ms: 0,
                allocs,
                frees,
                cert_cells_cap: 0,
                cert_cells_used: 0,
                sweep_fks_cap: 1,
                sweep_fks_used: 1,
                fallback_reserve_fks: None,
                stats: summarize(&mut times),
                non_sweep: None,
                wake_late: None,
                components_p50_us: None,
                components_p99_us: None,
            });
        }

        // 2. unit_sweep_1fk
        if should_run(cli, fx.name, "unit_sweep_1fk") {
            let (used, allocs, frees) = counted(|| {
                min_d.copy_from_slice(&md_in_init);
                let mut rem = 1usize;
                let _ = eval.sweep_linear_step_bufs_rt(
                    &fx.q_in_a, &fx.q_in_b, &c_in_init, &mut min_d, &mut rem, 1, "bench", &mut bufs,
                );
                1 - rem
            });
            ok &= allocs == 0 && frees == 0;
            for _ in 0..cli.warmup {
                min_d.copy_from_slice(&md_in_init);
                let mut rem = 1usize;
                let _ = eval.sweep_linear_step_bufs_rt(
                    &fx.q_in_a, &fx.q_in_b, &c_in_init, &mut min_d, &mut rem, 1, "bench", &mut bufs,
                );
            }
            let mut times = Vec::with_capacity(cli.iters);
            for _ in 0..cli.iters {
                min_d.copy_from_slice(&md_in_init);
                let mut rem = 1usize;
                let t0 = Instant::now();
                let _ = eval.sweep_linear_step_bufs_rt(
                    &fx.q_in_a, &fx.q_in_b, &c_in_init, &mut min_d, &mut rem, 1, "bench", &mut bufs,
                );
                times.push(t0.elapsed().as_secs_f64() * 1e6);
            }
            emit(&BenchRecord {
                kind: "unit",
                fixture: fx.name.into(),
                case: "unit_sweep_1fk".into(),
                slots: n,
                dof,
                iters: cli.iters,
                period_ms: 0,
                allocs,
                frees,
                cert_cells_cap: 0,
                cert_cells_used: 0,
                sweep_fks_cap: 1,
                sweep_fks_used: used,
                fallback_reserve_fks: None,
                stats: summarize(&mut times),
                non_sweep: None,
                wake_late: None,
                components_p50_us: None,
                components_p99_us: None,
            });
        }

        // 3. unit_cert_1cell
        if should_run(cli, fx.name, "unit_cert_1cell") {
            let (cells_used, allocs, frees) = counted(|| {
                min_d.copy_from_slice(&md_init);
                let mut b = RtCertBudget::for_cells(1, n, dof);
                let _ = eval.certify_linear_step_rt(
                    &fx.q_a, &fx.q_b, 0, &c0_init, &mut min_d, &mut b, "bench", &mut bufs,
                );
                b.cells_used
            });
            ok &= allocs == 0 && frees == 0;
            for _ in 0..cli.warmup {
                min_d.copy_from_slice(&md_init);
                let mut b = RtCertBudget::for_cells(1, n, dof);
                let _ = eval.certify_linear_step_rt(
                    &fx.q_a, &fx.q_b, 0, &c0_init, &mut min_d, &mut b, "bench", &mut bufs,
                );
            }
            let mut times = Vec::with_capacity(cli.iters);
            for _ in 0..cli.iters {
                min_d.copy_from_slice(&md_init);
                let mut b = RtCertBudget::for_cells(1, n, dof);
                let t0 = Instant::now();
                let _ = eval.certify_linear_step_rt(
                    &fx.q_a, &fx.q_b, 0, &c0_init, &mut min_d, &mut b, "bench", &mut bufs,
                );
                times.push(t0.elapsed().as_secs_f64() * 1e6);
            }
            emit(&BenchRecord {
                kind: "unit",
                fixture: fx.name.into(),
                case: "unit_cert_1cell".into(),
                slots: n,
                dof,
                iters: cli.iters,
                period_ms: 0,
                allocs,
                frees,
                cert_cells_cap: 1,
                cert_cells_used: cells_used,
                sweep_fks_cap: 0,
                sweep_fks_used: 0,
                fallback_reserve_fks: None,
                stats: summarize(&mut times),
                non_sweep: None,
                wake_late: None,
                components_p50_us: None,
                components_p99_us: None,
            });
        }

        // 4. unit_detail_write
        if should_run(cli, fx.name, "unit_detail_write") {
            let ((), allocs, frees) = counted(|| {
                eval.write_failure_detail_rt(&sample_err, &mut detail);
            });
            ok &= allocs == 0 && frees == 0;
            for _ in 0..cli.warmup {
                eval.write_failure_detail_rt(&sample_err, &mut detail);
            }
            let mut times = Vec::with_capacity(cli.iters);
            for _ in 0..cli.iters {
                let t0 = Instant::now();
                eval.write_failure_detail_rt(&sample_err, &mut detail);
                times.push(t0.elapsed().as_secs_f64() * 1e6);
            }
            emit(&BenchRecord {
                kind: "unit",
                fixture: fx.name.into(),
                case: "unit_detail_write".into(),
                slots: n,
                dof,
                iters: cli.iters,
                period_ms: 0,
                allocs,
                frees,
                cert_cells_cap: 0,
                cert_cells_used: 0,
                sweep_fks_cap: 0,
                sweep_fks_used: 0,
                fallback_reserve_fks: None,
                stats: summarize(&mut times),
                non_sweep: None,
                wake_late: None,
                components_p50_us: None,
                components_p99_us: None,
            });
        }

        // 5. unit_bridge_same_pose (0 cells)
        if should_run(cli, fx.name, "unit_bridge_same_pose") {
            let (cells_used, allocs, frees) = counted(|| {
                let mut b = RtCertBudget::for_cells(caps.bridge_cells, n, dof);
                eval.verify_live_bridge_with_identity_rt(
                    &fx.cert, fx.cert_id, &fx.q_b, &fx.q_b, &fx.q_goal, &mut b, "bench", &mut bufs,
                )
                .unwrap();
                b.cells_used
            });
            ok &= allocs == 0 && frees == 0;
            for _ in 0..cli.warmup {
                let mut b = RtCertBudget::for_cells(caps.bridge_cells, n, dof);
                let _ = eval.verify_live_bridge_with_identity_rt(
                    &fx.cert, fx.cert_id, &fx.q_b, &fx.q_b, &fx.q_goal, &mut b, "bench", &mut bufs,
                );
            }
            let mut times = Vec::with_capacity(cli.iters);
            for _ in 0..cli.iters {
                let mut b = RtCertBudget::for_cells(caps.bridge_cells, n, dof);
                let t0 = Instant::now();
                let _ = eval.verify_live_bridge_with_identity_rt(
                    &fx.cert, fx.cert_id, &fx.q_b, &fx.q_b, &fx.q_goal, &mut b, "bench", &mut bufs,
                );
                times.push(t0.elapsed().as_secs_f64() * 1e6);
            }
            emit(&BenchRecord {
                kind: "unit",
                fixture: fx.name.into(),
                case: "unit_bridge_same_pose".into(),
                slots: n,
                dof,
                iters: cli.iters,
                period_ms: 0,
                allocs,
                frees,
                cert_cells_cap: caps.bridge_cells,
                cert_cells_used: cells_used,
                sweep_fks_cap: 0,
                sweep_fks_used: 0,
                fallback_reserve_fks: None,
                stats: summarize(&mut times),
                non_sweep: None,
                wake_late: None,
                components_p50_us: None,
                components_p99_us: None,
            });
        }

        // 6. unit_bridge_distinct (hits derived bridge_cells cap)
        if should_run(cli, fx.name, "unit_bridge_distinct") {
            let (cells_used, allocs, frees) = counted(|| {
                let mut b = RtCertBudget::for_cells(caps.bridge_cells, n, dof);
                let _ = eval.verify_live_bridge_with_identity_rt(
                    &fx.cert, fx.cert_id, &fx.q_a, &fx.q_b, &fx.q_goal, &mut b, "bench", &mut bufs,
                );
                b.cells_used
            });
            ok &= allocs == 0 && frees == 0;
            for _ in 0..cli.warmup {
                let mut b = RtCertBudget::for_cells(caps.bridge_cells, n, dof);
                let _ = eval.verify_live_bridge_with_identity_rt(
                    &fx.cert, fx.cert_id, &fx.q_a, &fx.q_b, &fx.q_goal, &mut b, "bench", &mut bufs,
                );
            }
            let mut times = Vec::with_capacity(cli.iters);
            for _ in 0..cli.iters {
                let mut b = RtCertBudget::for_cells(caps.bridge_cells, n, dof);
                let t0 = Instant::now();
                let _ = eval.verify_live_bridge_with_identity_rt(
                    &fx.cert, fx.cert_id, &fx.q_a, &fx.q_b, &fx.q_goal, &mut b, "bench", &mut bufs,
                );
                times.push(t0.elapsed().as_secs_f64() * 1e6);
            }
            emit(&BenchRecord {
                kind: "unit",
                fixture: fx.name.into(),
                case: "unit_bridge_distinct".into(),
                slots: n,
                dof,
                iters: cli.iters,
                period_ms: 0,
                allocs,
                frees,
                cert_cells_cap: caps.bridge_cells,
                cert_cells_used: cells_used,
                sweep_fks_cap: 0,
                sweep_fks_used: 0,
                fallback_reserve_fks: None,
                stats: summarize(&mut times),
                non_sweep: None,
                wake_late: None,
                components_p50_us: None,
                components_p99_us: None,
            });
        }
    }

    // 7. Prewarmed production release with a calibrated workspace workload.
    let comp_case = format!("composite_{}", fx.name);
    if should_run(cli, fx.name, &comp_case) {
        let mut production = production::ProductionProbe::new(fx, caps, &eval, &mut bufs, (&c0_init, &md_init), (&c_in_init, &md_in_init));
        let mut component_bufs = EvalBufs::default();
        component_bufs.prepare_for(&fx.model, &fx.ws, &fx.cam, [0.0; 3]);
        let mut run_one = |bufs: &mut EvalBufs, min_d: &mut [f64], detail: &mut WorkspaceViolationDetail| {
            production.run(&mut production::StepInputs {
                grazing_clearance: &c_in_init,
                grazing_depths: &md_in_init,
                failure: &sample_err,
                bufs, min_d, detail,
            })
        };
        for _ in 0..cli.warmup.max(1) {
            run_one(&mut component_bufs, &mut min_d, &mut detail);
        }
        let mut allocs = 0;
        let mut frees = 0;
        let mut counts = None;

        let mut total_us = Vec::with_capacity(cli.iters);
        let mut non_sweep_us = Vec::with_capacity(cli.iters);
        let mut wake_late_us = Vec::with_capacity(cli.iters);
        let mut comp_samples: [Vec<f64>; 6] = std::array::from_fn(|_| Vec::with_capacity(cli.iters));
        // Bound the live fixture pool. Each batch's setup and destruction happen outside its
        // pacing window, which starts only after all of its releases are prewarmed.
        const RELEASE_BATCH_SIZE: usize = 16;
        let period = Duration::from_millis(cli.period_ms);
        for first in (0..cli.iters).step_by(RELEASE_BATCH_SIZE) {
            let mut releases: Vec<_> = (0..(cli.iters - first).min(RELEASE_BATCH_SIZE))
                .map(|_| production::PreparedRelease::new(fx))
                .collect();
            let _priority = cli.rt_fifo.then(|| ReleasePriority::raise(cli.rt_prio));
            let mut next_release = Instant::now() + period;
            for release in &mut releases {
                if cli.period_ms > 0 {
                    wake_late_us.push(pace_next(&mut next_release, period));
                }
                let (elapsed, work, release_allocs, release_frees) =
                    release.sample(fx.name, caps, || {
                        run_one(&mut component_bufs, &mut min_d, &mut detail)
                    });
                allocs += release_allocs;
                frees += release_frees;
                let sample = (work.cells, work.sweep, work.reserve);
                assert_eq!(*counts.get_or_insert(sample), sample);
                let comps = work.components;
                total_us.push(elapsed);
                non_sweep_us.push((elapsed - comps[3]).max(0.0));
                for (i, &v) in comps.iter().enumerate() {
                    comp_samples[i].push(v);
                }
            }
        }
        ok &= allocs == 0 && frees == 0;
        let mut p50s = [0.0f64; 6];
        let mut p99s = [0.0f64; 6];
        for (i, s) in comp_samples.iter_mut().enumerate() {
            let st = summarize(s);
            p50s[i] = st.p50_us;
            p99s[i] = st.p99_us;
        }
        let (cells_used, sweep_used, reserve_used) = counts.expect("sampled release");
        let cert_cap = caps.bridge_cells + caps.lead_cert_cells.min(2) + caps.fallback_cert_cells.min(1);
        assert_eq!(cells_used, cert_cap, "{} composite certificate cells", fx.name);
        assert_eq!(reserve_used, caps.fallback_sweep_fks);
        emit(&BenchRecord {
            kind: "composite",
            fixture: fx.name.into(),
            case: comp_case,
            slots: n,
            dof,
            iters: cli.iters,
            period_ms: cli.period_ms,
            allocs,
            frees,
            cert_cells_cap: cert_cap,
            cert_cells_used: cells_used,
            sweep_fks_cap: caps.parity_sweep_fks,
            sweep_fks_used: sweep_used,
            fallback_reserve_fks: Some(reserve_used),
            stats: summarize(&mut total_us),
            non_sweep: Some(summarize(&mut non_sweep_us)),
            wake_late: if cli.period_ms > 0 {
                Some(summarize(&mut wake_late_us))
            } else {
                None
            },
            components_p50_us: Some(ComponentBreakdownUs {
                bridge_us: p50s[0],
                lead_cert_us: p50s[1],
                fallback_cert_us: p50s[2],
                parity_sweep_us: p50s[3],
                point_evals_us: p50s[4],
                detail_write_us: p50s[5],
            }),
            components_p99_us: Some(ComponentBreakdownUs {
                bridge_us: p99s[0],
                lead_cert_us: p99s[1],
                fallback_cert_us: p99s[2],
                parity_sweep_us: p99s[3],
                point_evals_us: p99s[4],
                detail_write_us: p99s[5],
            }),
        });
    }

    let release_case = format!("production_release_{}", fx.name);
    if fx.is_shipped() && should_run(cli, fx.name, &release_case) {
        ok &= release_case::run(cli, fx, caps, &release_case, false);
    }
    let keepout_release_case = format!("production_release_keepout_{}", fx.name);
    if fx.is_shipped() && should_run(cli, fx.name, &keepout_release_case) {
        ok &= release_case::run(cli, fx, caps, &keepout_release_case, true);
    }

    let trial_case = format!("sweep_cap_trial_{}", fx.name);
    let trial_selected = cli
        .case_filter
        .as_deref()
        .is_some_and(|filter| filter.starts_with("sweep_cap_trial"));
    if (cli.trial.enabled() || trial_selected)
        && fx.is_shipped()
        && should_run(cli, fx.name, &trial_case)
    {
        ok &= sweep_trial::run(cli, fx, caps, (&c_in_init, &md_in_init), trial_case);
    }
    eval.recycle(&mut bufs);
    ok
}

fn main() {
    let cli = parse_cli();
    if cli.rt_fifo {
        ReleasePriority::require_normal();
    }
    let fixtures = [
        build_min_14x6_fixture(),
        build_shipped_fixture("shipped_k0_119x6", 0, 119),
        build_shipped_fixture("shipped_k1_135x6", 1, 135),
        build_shipped_fixture("shipped_k4_183x6", 4, 183),
        build_256x8_fixture(),
    ];
    let mut all_ok = true;
    for fx in &fixtures {
        if !run_fixture(&cli, fx) {
            all_ok = false;
        }
    }
    if !all_ok {
        eprintln!("FAIL: non-zero RT heap allocation/free detected");
        std::process::exit(1);
    }
}
