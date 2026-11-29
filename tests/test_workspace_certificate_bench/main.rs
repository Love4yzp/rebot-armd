//! Release-build RT workspace budget host baseline regression and zero-allocation gate (V5).
//!
//! Run in release mode to measure host baseline timings and verify `(0, 0)` RT heap allocations:
//! `cargo test --release --features testing --test test_workspace_certificate_bench -- --nocapture --test-threads=1`
//!
//! Device SG2002 latency gating lives in `tools/rt-bench/` + `scripts/rt_bench_device.sh` (V5);
//! `host*4` proxy assertions have been removed.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use armd::chain::{
    ArmModel, CertCurveKind, CertIdentity, ChainJointSpec, ChainSpec, EvalBufs, KinematicChain,
    ReturnWitnessKind, RtCertBudget, RtReleaseWsBudget, RtWorkspaceCaps, WorkspaceEvaluator,
    WorkspaceFailureKindRt, MAX_CELLS_PER_SEGMENT, MAX_RT_CERT_JOINTS, MAX_RT_CERT_SLOTS,
    MAX_RT_CERT_WORK,
};
use armd::kinematics::WorkspaceViolationDetail;
use armd::model::{ArmConfig, CameraMount, JointLimit, KeepoutBox, LinkCapsule, WorkspacePolicy};
use armd::trajectory::TrajectoryPlanner;

thread_local! {
    static WATCH: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
    static FREES: Cell<usize> = const { Cell::new(0) };
}
static BENCH_LOCK: Mutex<()> = Mutex::new(());

struct CountingAlloc;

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

fn build_8dof_arm() -> ArmModel {
    let mut xml = String::from(r#"<robot name="bench8"><link name="base_link"/>"#);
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
    let mut spec_joints = Vec::new();
    for j in 0..8 {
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
        tip_link: "link_8".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: spec_joints,
    };
    let chain = KinematicChain::from_urdf_str(&xml, &spec).expect("valid 8-DOF benchmark URDF");
    ArmModel::Chain(Arc::new(chain))
}

#[test]
fn rt_cert_cap_benchmark_8cells_256slots_8joints_all_unresolved_zero_alloc() {
    let _guard = BENCH_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let model = build_8dof_arm();
    assert_eq!(model.arm_dof(), MAX_RT_CERT_JOINTS, "benchmark arm must have exactly 8 joints");

    let q_a: [f32; 8] = [0.10, -0.40, 0.50, -0.30, 0.20, -0.25, 0.15, -0.10];
    let p_a = model.fk_f32(&q_a).unwrap().p;
    let mut q_b = q_a;
    q_b[0] += 0.08;
    q_b[1] -= 0.04;
    q_b[2] += 0.03;
    q_b[3] -= 0.02;
    q_b[4] += 0.02;
    q_b[5] -= 0.02;
    q_b[6] += 0.02;
    q_b[7] -= 0.02;
    let q_mid: [f32; 8] = std::array::from_fn(|i| 0.5 * (q_a[i] + q_b[i]));
    let p_mid = model.fk_f32(&q_mid).unwrap().p;
    let p_b = model.fk_f32(&q_b).unwrap().p;
    let (dx, dy) = (p_b[0] - p_a[0], p_b[1] - p_a[1]);
    assert!(dx.abs() > 1e-4 && dy.abs() > 1e-4, "step must move in X and Y: dx={dx} dy={dy}");
    let x_lo = if dx > 0.0 { p_a[0] - 0.15 } else { p_mid[0] };
    let x_hi = if dx > 0.0 { p_mid[0] } else { p_a[0] + 0.15 };
    let y_lo = if dy > 0.0 { p_a[1] - 0.15 } else { p_mid[1] };
    let y_hi = if dy > 0.0 { p_mid[1] } else { p_a[1] + 0.15 };

    let check_pts: Vec<[f32; 3]> = (1..=15).map(|i| [(i as f32) * 0.002, 0.0, 0.0]).collect();
    let mut keepouts = Vec::with_capacity(9);
    keepouts.push(KeepoutBox {
        name: "corner_unresolved".into(),
        min_m: [x_lo as f32, y_lo as f32, (p_a[2] - 0.20) as f32],
        max_m: [x_hi as f32, y_hi as f32, (p_a[2] + 0.20) as f32],
    });
    for bi in 1..9 {
        let base = 2.0 + (bi as f32) * 0.2;
        keepouts.push(KeepoutBox {
            name: format!("far_box_{bi}"),
            min_m: [base, base, base],
            max_m: [base + 0.1, base + 0.1, base + 0.1],
        });
    }
    let ws = WorkspacePolicy {
        floor_z_m: -2.0,
        box_min_m: [-2.0, -2.0, -2.0],
        box_max_m: [2.0, 2.0, 2.0],
        max_reach_m: None,
        check_points_end_m: check_pts,
        keepout_boxes: keepouts,
        link_capsules: Vec::new(),
        self_collision_enabled: false,
        self_collision_min_clearance_m: 0.0,
        self_collision_pairs: Vec::new(),
    };
    let cam = CameraMount::default();

    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
    let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
    assert_eq!(eval.total_slots, MAX_RT_CERT_SLOTS, "benchmark must hit exact 256-slot cap");
    let n = eval.total_slots;

    let mut c0_buf = eval.alloc_buf();
    eval.eval_into(&q_a, &mut c0_buf, "bench").unwrap();
    let md_buf = eval.init_min_depths(&c0_buf);
    let c0_init: Vec<f64> = c0_buf.as_slice()[..n].to_vec();
    let md_init: Vec<f64> = md_buf.as_slice()[..n].to_vec();
    let mut min_d = md_init.clone();

    min_d.copy_from_slice(&md_init);
    let mut budget = RtCertBudget::default_rt();
    assert_eq!(budget.remaining_work, MAX_RT_CERT_WORK);
    let (res, a0, f0) = counted(|| eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut budget, "bench", &mut bufs));
    let err = res.expect_err("all-unresolved corner step at cap must fail closed");
    assert!(
        matches!(err.kind, WorkspaceFailureKindRt::ReturnCertificate { witness, .. } if witness.kind == ReturnWitnessKind::ReturnUnverified),
        "expected ReturnUnverified witness at cap, got {:?}",
        err.kind
    );
    assert_eq!(budget.cells_used, MAX_CELLS_PER_SEGMENT, "must exercise all 8 cells at cap");
    assert_eq!(budget.remaining_work, 0, "must exhaust full 8x256x8 work cap");
    assert_eq!((a0, f0), (0, 0), "cap run must perform (0, 0) heap allocations/frees");

    min_d.copy_from_slice(&md_init);
    let (res2, a1, f1) = counted(|| eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut budget, "bench", &mut bufs));
    assert!(matches!(
        res2.unwrap_err().kind,
        WorkspaceFailureKindRt::ReturnCertificate { witness, .. } if witness.kind == ReturnWitnessKind::ReturnUnverified
    ));
    assert_eq!(budget.cells_used, MAX_CELLS_PER_SEGMENT, "exhausted budget must execute 0 extra cells");
    assert_eq!((a1, f1), (0, 0), "budget overflow refusal must perform (0, 0) allocs/frees");

    for _ in 0..20 {
        min_d.copy_from_slice(&md_init);
        let mut b = RtCertBudget::default_rt();
        let _ = eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut b, "bench", &mut bufs);
    }
    const ITERS: usize = 200;
    let mut times_us = Vec::with_capacity(ITERS);
    for _ in 0..ITERS {
        min_d.copy_from_slice(&md_init);
        let mut b = RtCertBudget::default_rt();
        let t0 = Instant::now();
        let r = eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut b, "bench", &mut bufs);
        let elapsed_us = t0.elapsed().as_secs_f64() * 1e6;
        assert!(r.is_err() && b.cells_used == MAX_CELLS_PER_SEGMENT && b.remaining_work == 0);
        times_us.push(elapsed_us);
    }
    eval.recycle(&mut bufs);
    times_us.sort_by(|a, b| a.total_cmp(b));
    println!(
        "RT_CERT_CAP_BENCH (8 cells x 256 slots x 8 joints, all unresolved, {ITERS} iters, debug_assertions={}): host min={:.1}us p50={:.1}us p95={:.1}us p99={:.1}us max={:.1}us (host baseline only; device gate in tools/rt-bench)",
        cfg!(debug_assertions),
        times_us[0],
        times_us[ITERS / 2],
        times_us[(ITERS * 95) / 100],
        times_us[(ITERS * 99) / 100],
        times_us[ITERS - 1],
    );
}

#[test]
fn rt_cert_cap_benchmark_capsule_keepout_256slots_8joints_per_tick_zero_alloc() {
    let _guard = BENCH_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let model = build_8dof_arm();
    assert_eq!(model.arm_dof(), MAX_RT_CERT_JOINTS);

    let q_a: [f32; 8] = [0.10, -0.40, 0.50, -0.30, 0.20, -0.25, 0.15, -0.10];
    let mut q_b = q_a;
    q_b[0] += 0.08;
    q_b[1] -= 0.04;
    q_b[2] += 0.03;
    q_b[3] -= 0.02;
    q_b[4] += 0.02;
    q_b[5] -= 0.02;
    q_b[6] += 0.02;
    q_b[7] -= 0.02;
    let q_mid: [f32; 8] = std::array::from_fn(|i| 0.5 * (q_a[i] + q_b[i]));
    let p_a = model.fk_f32(&q_a).unwrap().p;
    let p_mid = model.fk_f32(&q_mid).unwrap().p;
    let p_b = model.fk_f32(&q_b).unwrap().p;
    let (dx, dy) = (p_b[0] - p_a[0], p_b[1] - p_a[1]);
    assert!(dx.abs() > 1e-4 && dy.abs() > 1e-4);
    let x_lo = if dx > 0.0 { p_a[0] - 0.15 } else { p_mid[0] };
    let x_hi = if dx > 0.0 { p_mid[0] } else { p_a[0] + 0.15 };
    let y_lo = if dy > 0.0 { p_a[1] - 0.15 } else { p_mid[1] };
    let y_hi = if dy > 0.0 { p_mid[1] } else { p_a[1] + 0.15 };

    let check_pts: Vec<[f32; 3]> = (1..=7).map(|i| [(i as f32) * 0.002, 0.0, 0.0]).collect();
    let capsules: Vec<LinkCapsule> = (1..=8)
        .map(|i| LinkCapsule {
            id: format!("cap_link_{i}"),
            frame: format!("link_{i}"),
            a_m: [0.0, 0.0, 0.0],
            b_m: [0.04, 0.0, 0.0],
            radius_m: 0.025,
        })
        .collect();
    let mut keepouts = Vec::with_capacity(9);
    keepouts.push(KeepoutBox {
        name: "cap_corner_unresolved".into(),
        min_m: [x_lo as f32, y_lo as f32, (p_a[2] - 0.20) as f32],
        max_m: [x_hi as f32, y_hi as f32, (p_a[2] + 0.20) as f32],
    });
    for bi in 1..9 {
        let base = 2.0 + (bi as f32) * 0.2;
        keepouts.push(KeepoutBox {
            name: format!("cap_far_box_{bi}"),
            min_m: [base, base, base],
            max_m: [base + 0.1, base + 0.1, base + 0.1],
        });
    }
    let ws = WorkspacePolicy {
        floor_z_m: -2.0,
        box_min_m: [-2.0, -2.0, -2.0],
        box_max_m: [2.0, 2.0, 2.0],
        max_reach_m: None,
        check_points_end_m: check_pts,
        keepout_boxes: keepouts,
        link_capsules: capsules,
        self_collision_enabled: false,
        self_collision_min_clearance_m: 0.0,
        self_collision_pairs: Vec::new(),
    };
    let cam = CameraMount::default();

    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
    let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
    assert_eq!(eval.total_slots, MAX_RT_CERT_SLOTS);
    let n = eval.total_slots;

    let mut c0_buf = eval.alloc_buf();
    eval.eval_into(&q_a, &mut c0_buf, "bench_cap").unwrap();
    let md_buf = eval.init_min_depths(&c0_buf);
    let c0_init: Vec<f64> = c0_buf.as_slice()[..n].to_vec();
    let md_init: Vec<f64> = md_buf.as_slice()[..n].to_vec();
    let mut min_d = md_init.clone();

    let mut q_viol = q_a;
    q_viol[0] -= 0.08;
    min_d.copy_from_slice(&md_init);
    let mut b_empty = RtCertBudget::new(0);
    let (r_empty, a_empty, f_empty) = counted(|| {
        eval.certify_linear_step_rt(&q_a, &q_viol, 0, &c0_init, &mut min_d, &mut b_empty, "bench_cap", &mut bufs)
    });
    assert!(matches!(
        r_empty.unwrap_err().kind,
        WorkspaceFailureKindRt::ReturnCertificate { witness, .. } if witness.kind == ReturnWitnessKind::ReturnUnverified
    ));
    assert_eq!((a_empty, f_empty), (0, 0));

    min_d.copy_from_slice(&md_init);
    let mut tick_budget = RtCertBudget::default_rt();
    let ((), a_tick, f_tick) = counted(|| {
        for _ in 0..3 {
            min_d.copy_from_slice(&md_init);
            let res = eval.certify_linear_step_rt(
                &q_a, &q_b, 0, &c0_init, &mut min_d, &mut tick_budget, "bench_cap", &mut bufs,
            );
            assert!(matches!(
                res.unwrap_err().kind,
                WorkspaceFailureKindRt::ReturnCertificate { witness, .. } if witness.kind == ReturnWitnessKind::ReturnUnverified
            ));
        }
    });
    assert_eq!(tick_budget.cells_used, MAX_CELLS_PER_SEGMENT);
    assert_eq!(tick_budget.remaining_work, 0);
    assert_eq!((a_tick, f_tick), (0, 0));

    for _ in 0..20 {
        let mut b = RtCertBudget::default_rt();
        for _ in 0..3 {
            min_d.copy_from_slice(&md_init);
            let _ = eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut b, "bench_cap", &mut bufs);
        }
    }
    const ITERS: usize = 200;
    let mut times_us = Vec::with_capacity(ITERS);
    for _ in 0..ITERS {
        let mut b = RtCertBudget::default_rt();
        let t0 = Instant::now();
        for _ in 0..3 {
            min_d.copy_from_slice(&md_init);
            let _ = eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut b, "bench_cap", &mut bufs);
        }
        let elapsed_us = t0.elapsed().as_secs_f64() * 1e6;
        assert_eq!(b.cells_used, MAX_CELLS_PER_SEGMENT);
        assert_eq!(b.remaining_work, 0);
        times_us.push(elapsed_us);
    }
    eval.recycle(&mut bufs);
    times_us.sort_by(|a, b| a.total_cmp(b));
    println!(
        "RT_CERT_CAP_BENCH_CAPSULE_KEEPOUT (8 cells x 256 slots x 8 joints, 8 caps + 9 keepouts, 3 cands/tick, {ITERS} iters, debug_assertions={}): host min={:.1}us p50={:.1}us p95={:.1}us p99={:.1}us max={:.1}us (host baseline only; device gate in tools/rt-bench)",
        cfg!(debug_assertions),
        times_us[0],
        times_us[ITERS / 2],
        times_us[(ITERS * 95) / 100],
        times_us[(ITERS * 99) / 100],
        times_us[ITERS - 1],
    );
}

fn run_composite_release_bench(
    label: &str,
    model: &ArmModel,
    ws: &WorkspacePolicy,
    cam: &CameraMount,
    q_a: &[f32],
    q_b: &[f32],
    q_in_a: &[f32],
    q_in_b: &[f32],
    limits: &[JointLimit],
) {
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(model, ws, cam, [0.0; 3]);
    let eval = WorkspaceEvaluator::new_with_tcp_in(model, ws, cam, [0.0; 3], &mut bufs);
    let n = eval.total_slots;
    let dof = model.arm_dof();
    let caps = RtWorkspaceCaps::derive(n, dof);

    let zeros = vec![0.0f32; q_a.len()];
    let mut candidates: Vec<Vec<f32>> = vec![q_a.iter().zip(q_b).map(|(&a, &b)| b + 0.5 * (b - a)).collect()];
    for j in 0..dof.min(3) {
        for &delta in &[0.25f32, -0.25, 0.45, -0.45] {
            let mut c = q_b.to_vec();
            c[j] += delta;
            candidates.push(c);
        }
    }
    let (q_goal, cert) = candidates
        .into_iter()
        .find_map(|qg| {
            let t = TrajectoryPlanner::plan(q_b, &zeros, &qg, &zeros, Some(0.4), limits).ok()?;
            let c = eval.certify_quintic_from_measured(None, &t, 1, 1, "bench_prep").ok()?;
            Some((qg, c.with_identity(1, 0, 0)))
        })
        .expect("off-thread cert at q_b");
    let cert_id = CertIdentity {
        curve: CertCurveKind::Quintic,
        workspace_revision: 1,
        authority_epoch: 1,
        stop_generation: 1,
        parent_id: 0,
        child_seq: 0,
        dof: q_a.len(),
    };

    let mut c0_buf = eval.alloc_buf();
    eval.eval_into(q_a, &mut c0_buf, "bench_comp").unwrap();
    let md_buf = eval.init_min_depths(&c0_buf);
    let c0_init: Vec<f64> = c0_buf.as_slice()[..n].to_vec();
    let md_init: Vec<f64> = md_buf.as_slice()[..n].to_vec();

    let mut c_in_buf = eval.alloc_buf();
    eval.eval_into(q_in_a, &mut c_in_buf, "bench_comp_in").unwrap();
    let md_in_buf = eval.init_min_depths(&c_in_buf);
    assert!(
        !WorkspaceEvaluator::any_outside(md_in_buf.as_slice()),
        "{label}: inside-start pose must be clear of all {n} slots"
    );
    let c_in_init: Vec<f64> = c_in_buf.as_slice()[..n].to_vec();
    let md_in_init: Vec<f64> = md_in_buf.as_slice()[..n].to_vec();

    let mut min_d = md_init.clone();
    let mut detail = WorkspaceViolationDetail::preallocated_rt();

    let run_one = |bufs: &mut EvalBufs, min_d: &mut [f64], detail: &mut WorkspaceViolationDetail| -> (RtReleaseWsBudget, usize, [f64; 6]) {
        let mut rel = RtReleaseWsBudget::for_caps(caps);
        let mut comp_us = [0.0f64; 6];

        // 1. Live install bridge check (`verify_live_bridge_with_identity_rt`, capped at caps.bridge_cells).
        let t0 = Instant::now();
        let _ = eval.verify_live_bridge_with_identity_rt(
            &cert, cert_id, q_a, q_b, &q_goal, &mut rel.install, "bench_comp", bufs,
        );
        comp_us[0] = t0.elapsed().as_secs_f64() * 1e6;

        // 2. Lead outside-start cert (capped at caps.lead_cert_cells).
        let t1 = Instant::now();
        let mut last_err = None;
        if caps.lead_cert_cells > 0 {
            for _ in 0..2 {
                min_d.copy_from_slice(&md_init);
                if let Err(e) = eval.certify_linear_step_rt(q_a, q_b, 0, &c0_init, min_d, &mut rel.lead, "bench_comp", bufs) {
                    last_err = Some(e);
                }
            }
        }
        comp_us[1] = t1.elapsed().as_secs_f64() * 1e6;

        // 3. Fallback outside-start cert (capped at caps.fallback_cert_cells).
        let t2 = Instant::now();
        if caps.fallback_cert_cells > 0 {
            min_d.copy_from_slice(&md_init);
            if let Err(e) = eval.certify_linear_step_rt(q_a, q_b, 0, &c0_init, min_d, &mut rel.fallback, "bench_comp", bufs) {
                last_err = Some(e);
            }
        }
        comp_us[2] = t2.elapsed().as_secs_f64() * 1e6;

        // 4. V3 parity legacy inside-start sweep exhausting derived caps.parity_sweep_fks.
        let t3 = Instant::now();
        min_d.copy_from_slice(&md_in_init);
        let mut sweep_rem = caps.parity_sweep_fks;
        if let Err(e) = eval.sweep_linear_step_bufs_rt(
            q_in_a, q_in_b, &c_in_init, min_d, &mut sweep_rem, caps.parity_sweep_fks, "bench_comp", bufs,
        ) {
            if last_err.is_none() {
                last_err = Some(e);
            }
        }
        comp_us[3] = t3.elapsed().as_secs_f64() * 1e6;

        // 5. Per-candidate pose evaluations (4 FKs across lead + fallback).
        let t4 = Instant::now();
        for _ in 0..4 {
            let _ = eval.eval_into_bufs_rt(q_a, "bench_comp", bufs);
        }
        comp_us[4] = t4.elapsed().as_secs_f64() * 1e6;

        // 6. Failure-detail write into preallocated detail buffer.
        let t5 = Instant::now();
        if let Some(err) = last_err {
            eval.write_failure_detail_rt(&err, detail);
        }
        comp_us[5] = t5.elapsed().as_secs_f64() * 1e6;

        (rel, caps.parity_sweep_fks - sweep_rem, comp_us)
    };

    let ((rel_check, sweep_used, _), a_rel, f_rel) =
        counted(|| run_one(&mut bufs, &mut min_d, &mut detail));
    assert_eq!(rel_check.install.cells_used, caps.bridge_cells, "{label}: bridge must hit derived cap");
    assert_eq!(rel_check.lead.cells_used, caps.lead_cert_cells, "{label}: lead cert must hit derived cap");
    assert_eq!(rel_check.fallback.cells_used, caps.fallback_cert_cells, "{label}: fallback cert must hit derived cap");
    assert_eq!(sweep_used, caps.parity_sweep_fks, "{label}: sweep must consume derived parity_sweep_fks");
    assert!(detail.constraint_id.is_some(), "{label}: failure detail must populate constraint_id");
    assert_eq!((a_rel, f_rel), (0, 0), "{label}: composite release must perform (0, 0) allocs/frees");

    for _ in 0..30 {
        let _ = run_one(&mut bufs, &mut min_d, &mut detail);
    }
    const ITERS: usize = 200;
    let mut times_us = Vec::with_capacity(ITERS);
    let mut comp_samples: [Vec<f64>; 6] = std::array::from_fn(|_| Vec::with_capacity(ITERS));
    for _ in 0..ITERS {
        let t0 = Instant::now();
        let (r, sw, comps) = run_one(&mut bufs, &mut min_d, &mut detail);
        let elapsed_us = t0.elapsed().as_secs_f64() * 1e6;
        assert_eq!(r.total_cells_used(), caps.bridge_cells + caps.lead_cert_cells + caps.fallback_cert_cells);
        assert_eq!(sw, caps.parity_sweep_fks);
        times_us.push(elapsed_us);
        for (i, &c) in comps.iter().enumerate() {
            comp_samples[i].push(c);
        }
    }
    eval.recycle(&mut bufs);
    times_us.sort_by(|a, b| a.total_cmp(b));
    for s in &mut comp_samples {
        s.sort_by(|a, b| a.total_cmp(b));
    }
    println!(
        "RT_CERT_CAP_BENCH_COMPOSITE_RELEASE ({label}, {n} slots x {dof} dof, bridge={} lead={} fb={} sweep={} + 4 meas + detail, {ITERS} iters, debug_assertions={}): host min={:.1}us p50={:.1}us p95={:.1}us p99={:.1}us max={:.1}us | p50 breakdown host us: bridge={:.1} lead={:.1} fb={:.1} sweep={:.1} meas4={:.1} detail={:.1}",
        caps.bridge_cells,
        caps.lead_cert_cells,
        caps.fallback_cert_cells,
        caps.parity_sweep_fks,
        cfg!(debug_assertions),
        times_us[0],
        times_us[ITERS / 2],
        times_us[(ITERS * 95) / 100],
        times_us[(ITERS * 99) / 100],
        times_us[ITERS - 1],
        comp_samples[0][ITERS / 2],
        comp_samples[1][ITERS / 2],
        comp_samples[2][ITERS / 2],
        comp_samples[3][ITERS / 2],
        comp_samples[4][ITERS / 2],
        comp_samples[5][ITERS / 2],
    );
}

/// V5 host baseline regression for V1-V3 composite releases at both shipped K=1 (135x6) and max
/// 256x8 (8 caps + 9 keepouts): verifies `(0, 0)` heap allocations and derived cap exhaustion.
#[test]
fn rt_cert_cap_benchmark_composite_release_worst_case_zero_alloc() {
    let _guard = BENCH_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    // Case 1: Shipped B601-DM K=1 (135 slots x 6 arm DOF).
    {
        let mut cfg = ArmConfig::rebot_dm();
        let q_a: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];
        let mut q_b = q_a;
        q_b[0] += 0.08;
        q_b[1] -= 0.04;
        q_b[2] += 0.03;
        let q_mid: [f32; 7] = std::array::from_fn(|i| 0.5 * (q_a[i] + q_b[i]));
        let p_a = cfg.arm_model.fk_f32(&q_a).unwrap().p;
        let p_mid = cfg.arm_model.fk_f32(&q_mid).unwrap().p;
        let p_b = cfg.arm_model.fk_f32(&q_b).unwrap().p;
        let (dx, dy) = (p_b[0] - p_a[0], p_b[1] - p_a[1]);
        let sx = (dx.abs() * 0.65).max(0.015);
        let sy = (dy.abs() * 0.65).max(0.015);
        let x_lo = if dx > 0.0 { p_mid[0] - sx } else { p_mid[0] };
        let x_hi = if dx > 0.0 { p_mid[0] } else { p_mid[0] + sx };
        let y_lo = if dy > 0.0 { p_mid[1] - sy } else { p_mid[1] };
        let y_hi = if dy > 0.0 { p_mid[1] } else { p_mid[1] + sy };
        let z_lo = p_a[2].min(p_mid[2]) - 0.015;
        let z_hi = p_a[2].max(p_mid[2]) + 0.015;

        let mut q_in_a = q_a;
        let z_plus = {
            let mut qp = q_a;
            qp[1] += 0.08;
            cfg.arm_model.fk_f32(&qp).unwrap().p[2]
        };
        let z_minus = {
            let mut qm = q_a;
            qm[1] -= 0.08;
            cfg.arm_model.fk_f32(&qm).unwrap().p[2]
        };
        q_in_a[1] += if z_plus > z_minus { 0.08 } else { -0.08 };
        q_in_a[0] = -1.6;
        let ws = cfg.workspace.as_mut().unwrap();
        ws.floor_z_m = -2.0;
        ws.box_min_m = [-2.0, -2.0, -2.0];
        ws.box_max_m = [2.0, 2.0, 2.0];
        ws.keepout_boxes.clear();
        let (max_z_in, reach_j1) = {
            let ev_p = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
            let mut c_p = ev_p.alloc_buf();
            ev_p.eval_into(&q_in_a, &mut c_p, "probe").unwrap();
            let mut best = (f64::NEG_INFINITY, 0usize);
            for gi in 0..ev_p.num_geoms {
                let z = 2.0 - c_p.as_slice()[gi * ev_p.slots_per_geom + 6];
                if z > best.0 { best = (z, gi); }
            }
            let r = ev_p.geom_bound(best.1, &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0], 6).max(0.15);
            (best.0, r)
        };
        let mut q_in_b = q_in_a;
        q_in_b[0] = q_in_a[0] + (0.42 / reach_j1) as f32;
        ws.box_max_m[2] = (max_z_in + 0.0002) as f32;
        ws.keepout_boxes.push(KeepoutBox {
            name: "shipped_k1_corner".into(),
            min_m: [x_lo as f32, y_lo as f32, z_lo as f32],
            max_m: [x_hi as f32, y_hi as f32, z_hi as f32],
        });
        run_composite_release_bench(
            "shipped_K1_135x6",
            &cfg.arm_model,
            ws,
            &cfg.camera_mount,
            &q_a,
            &q_b,
            &q_in_a,
            &q_in_b,
            &cfg.limits,
        );
    }

    // Case 2: Max-cap 256 slots x 8 joints (8 link capsules + 9 keepouts).
    {
        let model = build_8dof_arm();
        let q_a: [f32; 8] = [0.10, -0.40, 0.50, -0.30, 0.20, -0.25, 0.15, -0.10];
        let mut q_b = q_a;
        q_b[0] += 0.08;
        q_b[1] -= 0.04;
        q_b[2] += 0.03;
        q_b[3] -= 0.02;
        q_b[4] += 0.02;
        q_b[5] -= 0.02;
        q_b[6] += 0.02;
        q_b[7] -= 0.02;
        let q_mid: [f32; 8] = std::array::from_fn(|i| 0.5 * (q_a[i] + q_b[i]));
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

        let mut q_in_a = q_a;
        let z_plus = {
            let mut qp = q_a;
            qp[1] += 0.08;
            model.fk_f32(&qp).unwrap().p[2]
        };
        let z_minus = {
            let mut qm = q_a;
            qm[1] -= 0.08;
            model.fk_f32(&qm).unwrap().p[2]
        };
        q_in_a[1] += if z_plus > z_minus { 0.20 } else { -0.20 };
        q_in_a[0] = -1.6;

        let check_pts: Vec<[f32; 3]> = (1..=7).map(|i| [(i as f32) * 0.002, 0.0, 0.0]).collect();
        let capsules: Vec<LinkCapsule> = (1..=8)
            .map(|i| LinkCapsule {
                id: format!("rel_cap_{i}"),
                frame: format!("link_{i}"),
                a_m: [0.0, 0.0, 0.0],
                b_m: [0.02, 0.0, 0.0],
                radius_m: 0.010,
            })
            .collect();
        let probe_ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, -2.0, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: check_pts.clone(),
            keepout_boxes: Vec::new(),
            link_capsules: capsules.clone(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let cam = CameraMount::default();
        let (max_z_in, reach_j1) = {
            let ev_p = WorkspaceEvaluator::new_with_tcp(&model, &probe_ws, &cam, [0.0; 3]);
            let mut c_p = ev_p.alloc_buf();
            ev_p.eval_into(&q_in_a, &mut c_p, "probe").unwrap();
            let mut best = (f64::NEG_INFINITY, 0usize);
            for gi in 0..ev_p.num_geoms {
                let z = 2.0 - c_p.as_slice()[gi * ev_p.slots_per_geom + 6];
                if z > best.0 { best = (z, gi); }
            }
            let r = ev_p.geom_bound(best.1, &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 8).max(0.15);
            (best.0, r)
        };
        let mut q_in_b = q_in_a;
        q_in_b[0] = q_in_a[0] + (0.42 / reach_j1) as f32;
        let mut keepouts = Vec::with_capacity(9);
        keepouts.push(KeepoutBox {
            name: "rel_corner_unresolved".into(),
            min_m: [x_lo as f32, y_lo as f32, z_lo as f32],
            max_m: [x_hi as f32, y_hi as f32, z_hi as f32],
        });
        for bi in 1..9 {
            let base = 2.0 + (bi as f32) * 0.2;
            keepouts.push(KeepoutBox {
                name: format!("rel_far_{bi}"),
                min_m: [base, base, base],
                max_m: [base + 0.1, base + 0.1, base + 0.1],
            });
        }
        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, -2.0, -2.0],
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
        run_composite_release_bench(
            "max_256x8",
            &model,
            &ws,
            &cam,
            &q_a,
            &q_b,
            &q_in_a,
            &q_in_b,
            &limits,
        );
    }
}
