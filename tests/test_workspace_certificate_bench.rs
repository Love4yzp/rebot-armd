//! Release-build RT certification cap benchmark and zero-allocation / fail-closed gate
//! for W2-WS: **8 cells × 256 slots × 8 joints**, ALL 8 cells unresolved.
//!
//! Run in release mode to measure host latency and SG2002 ×4 estimate against the 5 ms tick budget:
//! `cargo test --release --test test_workspace_certificate_bench -- --nocapture`

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use armd::chain::{
    ArmModel, ChainJointSpec, ChainSpec, EvalBufs, KinematicChain, ReturnWitnessKind, RtCertBudget,
    RtReleaseCertBudget, WorkspaceEvaluator, WorkspaceFailureKindRt, MAX_CELLS_PER_SEGMENT,
    MAX_RT_CERT_JOINTS, MAX_RT_CERT_SLOTS, MAX_RT_CERT_WORK, MAX_RT_FALLBACK_CERT_WORK,
    MAX_RT_RELEASE_CERT_WORK,
};
use armd::model::{CameraMount, KeepoutBox, WorkspacePolicy};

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
    // Small multi-joint step moving monotonically in (+X, +Y) across a keepout box corner at 50%
    // so the corner feature switch (`g_x == g_y == 0`, `dclr = None`) forces ALL 8 cells to stay
    // unresolved across every single subdivision!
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
    // Orient corner relative to actual motion sign along X and Y so q_a is strictly inside the box,
    // q_b is strictly outside, and q_mid sits directly on the (X, Y) corner ridge!
    let (dx, dy) = (p_b[0] - p_a[0], p_b[1] - p_a[1]);
    assert!(dx.abs() > 1e-4 && dy.abs() > 1e-4, "step must move in X and Y: dx={dx} dy={dy}");
    let x_lo = if dx > 0.0 { p_a[0] - 0.15 } else { p_mid[0] };
    let x_hi = if dx > 0.0 { p_mid[0] } else { p_a[0] + 0.15 };
    let y_lo = if dy > 0.0 { p_a[1] - 0.15 } else { p_mid[1] };
    let y_hi = if dy > 0.0 { p_mid[1] } else { p_a[1] + 0.15 };

    // 16 end geometries (end_origin + 15 check points) × 16 slots/geom (7 box/floor + 9 keepout boxes) = 256 slots exact!
    let mut check_pts = Vec::with_capacity(15);
    for i in 1..=15 {
        check_pts.push([(i as f32) * 0.002, 0.0, 0.0]);
    }
    let mut keepouts = Vec::with_capacity(9);
    // Corner box on slot 0..15 forces every cell straddling u=0.5 to remain unresolved (feature switch).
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

    // 1. Single cap run: verify ALL 8 cells execute, budget exhausts to 0, fails closed with ReturnUnverified, (0, 0) allocs/frees!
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
    assert_eq!(budget.remaining_work, 0, "must exhaust full 8×256×8 work cap");
    assert_eq!((a0, f0), (0, 0), "cap run must perform (0, 0) heap allocations/frees");

    // 2. Second candidate sharing the exhausted budget fails closed immediately with 0 extra cells and (0, 0) allocs!
    min_d.copy_from_slice(&md_init);
    let (res2, a1, f1) = counted(|| eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, &mut min_d, &mut budget, "bench", &mut bufs));
    assert!(matches!(
        res2.unwrap_err().kind,
        WorkspaceFailureKindRt::ReturnCertificate { witness, .. } if witness.kind == ReturnWitnessKind::ReturnUnverified
    ));
    assert_eq!(budget.cells_used, MAX_CELLS_PER_SEGMENT, "exhausted budget must execute 0 extra cells");
    assert_eq!((a1, f1), (0, 0), "budget overflow refusal must perform (0, 0) allocs/frees");

    // 3. Benchmark timing: 20 warmup runs + 200 measured runs at exact cap (all 8 cells unresolved).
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
    let min_us = times_us[0];
    let p50_us = times_us[ITERS / 2];
    let p95_us = times_us[(ITERS * 95) / 100];
    let p99_us = times_us[(ITERS * 99) / 100];
    let max_us = times_us[ITERS - 1];
    let sg2002_p50_ms = (p50_us * 4.0) / 1000.0;
    let sg2002_p99_ms = (p99_us * 4.0) / 1000.0;
    let sg2002_max_ms = (max_us * 4.0) / 1000.0;
    println!(
        "RT_CERT_CAP_BENCH (8 cells x 256 slots x 8 joints, all unresolved, {ITERS} iters, debug_assertions={}): host min={min_us:.1}us p50={p50_us:.1}us p95={p95_us:.1}us p99={p99_us:.1}us max={max_us:.1}us | host*4 est: p50={sg2002_p50_ms:.3}ms p99={sg2002_p99_ms:.3}ms max={sg2002_max_ms:.3}ms (SG2002 budget=5.000ms)",
        cfg!(debug_assertions),
    );
    if !cfg!(debug_assertions) {
        assert!(
            sg2002_p99_ms <= 5.0,
            "F5: points-only RT cert cap host*4 p99={sg2002_p99_ms:.3}ms exceeds 5.0 ms budget"
        );
    }
}

/// F5 + F6 + F7: Capsule + keep-out 8-DOF, 256-slot, 8-cell all-unresolved per-tick cap benchmark
/// (shared `RtCertBudget` across multiple candidates, zero alloc/free, charge-before-endpoint-eval,
/// and release assertion `host*4 p99 <= 5.0 ms`).
#[test]
fn rt_cert_cap_benchmark_capsule_keepout_256slots_8joints_per_tick_zero_alloc() {
    let _guard = BENCH_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    use armd::model::LinkCapsule;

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

    // 8 end points (end_origin + 7 check points) + 8 link capsules (link_1..link_8) = 16 geoms,
    // × 16 slots/geom (7 box/floor + 9 keepout boxes) = 256 slots exact!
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
    // Corner box intersecting link_8 capsule + end_origin so capsule+keepout cells remain unresolved!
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
    assert_eq!(eval.total_slots, MAX_RT_CERT_SLOTS, "capsule+keepout benchmark must hit exact 256-slot cap");
    let n = eval.total_slots;

    let mut c0_buf = eval.alloc_buf();
    eval.eval_into(&q_a, &mut c0_buf, "bench_cap").unwrap();
    let md_buf = eval.init_min_depths(&c0_buf);
    let c0_init: Vec<f64> = c0_buf.as_slice()[..n].to_vec();
    let md_init: Vec<f64> = md_buf.as_slice()[..n].to_vec();
    let mut min_d = md_init.clone();

    // F7: Charging before endpoint evaluation — with 0 remaining work, even a violating endpoint
    // MUST fail closed immediately with ReturnUnverified (NOT Violation from an uncharged FK eval).
    let mut q_viol = q_a;
    q_viol[0] -= 0.08; // moves deeper into cap_corner_unresolved
    min_d.copy_from_slice(&md_init);
    let mut b_empty = RtCertBudget::new(0);
    let (r_empty, a_empty, f_empty) = counted(|| {
        eval.certify_linear_step_rt(&q_a, &q_viol, 0, &c0_init, &mut min_d, &mut b_empty, "bench_cap", &mut bufs)
    });
    assert!(
        matches!(
            r_empty.unwrap_err().kind,
            WorkspaceFailureKindRt::ReturnCertificate { witness, .. } if witness.kind == ReturnWitnessKind::ReturnUnverified
        ),
        "F7: exhausted budget must fail closed BEFORE endpoint FK eval with ReturnUnverified"
    );
    assert_eq!((a_empty, f_empty), (0, 0));

    // Shared per-tick worst case: 3 candidates in one tick sharing one RtCertBudget.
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
    assert_eq!(tick_budget.cells_used, MAX_CELLS_PER_SEGMENT, "shared per-tick budget caps total cells at 8");
    assert_eq!(tick_budget.remaining_work, 0);
    assert_eq!((a_tick, f_tick), (0, 0), "capsule+keepout per-tick worst case must do (0, 0) allocs/frees");

    // Timing: 20 warmup + 200 measured full-tick runs (3 candidates sharing 1 per-tick budget).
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
    let min_us = times_us[0];
    let p50_us = times_us[ITERS / 2];
    let p95_us = times_us[(ITERS * 95) / 100];
    let p99_us = times_us[(ITERS * 99) / 100];
    let max_us = times_us[ITERS - 1];
    let sg2002_p50_ms = (p50_us * 4.0) / 1000.0;
    let sg2002_p99_ms = (p99_us * 4.0) / 1000.0;
    let sg2002_max_ms = (max_us * 4.0) / 1000.0;
    println!(
        "RT_CERT_CAP_BENCH_CAPSULE_KEEPOUT (8 cells x 256 slots x 8 joints, 8 caps + 9 keepouts, 3 cands/tick, {ITERS} iters, debug_assertions={}): host min={min_us:.1}us p50={p50_us:.1}us p95={p95_us:.1}us p99={p99_us:.1}us max={max_us:.1}us | host*4 est: p50={sg2002_p50_ms:.3}ms p99={sg2002_p99_ms:.3}ms max={sg2002_max_ms:.3}ms (SG2002 budget=5.000ms)",
        cfg!(debug_assertions),
    );
    if !cfg!(debug_assertions) {
        assert!(
            sg2002_p99_ms <= 5.0,
            "F5: capsule+keepout RT cert cap host*4 p99={sg2002_p99_ms:.3}ms exceeds 5.0 ms budget"
        );
    }
}

/// G3: Per-release worst-case benchmark (`install live-bridge + lead candidates + reserved fallback`
/// sharing ONE `RtReleaseCertBudget` on 8-DOF / 256-slot / 8 link capsules + 9 keepouts):
/// exhausts the entire primary slice (8 cells across install + lead) AND the entire reserved
/// fallback slice (4 cells across braking fallback) = 12 full unresolved max-cap cells per release,
/// verifying (0, 0) allocs/frees and release assertion `host*4 p99 <= 5.0 ms`.
#[test]
fn rt_cert_cap_benchmark_per_release_install_lead_fallback_worst_case_zero_alloc() {
    let _guard = BENCH_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    use armd::chain::{CertCurveKind, ReturnCertificate};
    use armd::model::LinkCapsule;

    let model = build_8dof_arm();
    assert_eq!(model.arm_dof(), MAX_RT_CERT_JOINTS);
    assert_eq!(MAX_RT_RELEASE_CERT_WORK, MAX_RT_CERT_WORK + MAX_RT_FALLBACK_CERT_WORK);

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
            id: format!("rel_cap_{i}"),
            frame: format!("link_{i}"),
            a_m: [0.0, 0.0, 0.0],
            b_m: [0.04, 0.0, 0.0],
            radius_m: 0.025,
        })
        .collect();
    let mut keepouts = Vec::with_capacity(9);
    keepouts.push(KeepoutBox {
        name: "rel_corner_unresolved".into(),
        min_m: [x_lo as f32, y_lo as f32, (p_a[2] - 0.20) as f32],
        max_m: [x_hi as f32, y_hi as f32, (p_a[2] + 0.20) as f32],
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
    eval.eval_into(&q_a, &mut c0_buf, "bench_rel").unwrap();
    let md_buf = eval.init_min_depths(&c0_buf);
    let c0_init: Vec<f64> = c0_buf.as_slice()[..n].to_vec();
    let md_init: Vec<f64> = md_buf.as_slice()[..n].to_vec();
    let mut min_d = md_init.clone();
    // Build a matching ReturnCertificate for the live-bridge install phase (`q_a -> q_b`).
    let req_zero = vec![0.0f64; n];
    let cert = ReturnCertificate::from_entry_depths(
        CertCurveKind::Linear, 1, 1, 8, &md_init, &req_zero, true,
    )
    .expect("<=32 intruding slots");

    // One worst-case release:
    // 1. Install live-bridge (`verify_live_bridge_for_certificate_rt` draws from `rel.primary`)
    // 2. Lead candidates (`certify_linear_step_rt` draws from same `rel.primary`, capped at 8 total)
    // 3. Reserved braking fallback (`certify_linear_step_rt` draws from `rel.fallback`, 4 full cells)
    let run_one_release = |bufs: &mut EvalBufs, min_d: &mut [f64]| -> RtReleaseCertBudget {
        let mut rel = RtReleaseCertBudget::default_rt();
        // Step 3 install live bridge (consumes all 8 primary cells on corner):
        let _ = eval.verify_live_bridge_for_certificate_rt(
            &cert, CertCurveKind::Linear, &q_a, &q_b, &q_b, 1, 1, 8, &mut rel.primary, "bench_rel", bufs,
        );
        // Step 5 lead candidates (2 attempts against already-exhausted primary -> 0 extra cells):
        for _ in 0..2 {
            min_d.copy_from_slice(&md_init);
            let _ = eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, min_d, &mut rel.primary, "bench_rel", bufs);
        }
        // Step 5 braking fallback (2 candidates drawing from reserved 4-cell fallback slice):
        for _ in 0..2 {
            min_d.copy_from_slice(&md_init);
            let _ = eval.certify_linear_step_rt(&q_a, &q_b, 0, &c0_init, min_d, &mut rel.fallback, "bench_rel", bufs);
        }
        rel
    };

    let (rel_check, a_rel, f_rel) = counted(|| run_one_release(&mut bufs, &mut min_d));
    assert_eq!(rel_check.primary.cells_used, MAX_CELLS_PER_SEGMENT, "primary slice capped at 8 cells across install+lead");
    assert_eq!(rel_check.primary.remaining_work, 0);
    assert_eq!(rel_check.fallback.cells_used, 4, "reserved fallback slice executes full 4 max-cap cells");
    assert_eq!(rel_check.fallback.remaining_work, 0);
    assert_eq!(rel_check.total_cells_used(), 12);
    assert_eq!((a_rel, f_rel), (0, 0), "per-release worst case must perform (0, 0) allocs/frees");

    for _ in 0..20 {
        let _ = run_one_release(&mut bufs, &mut min_d);
    }
    const ITERS: usize = 200;
    let mut times_us = Vec::with_capacity(ITERS);
    for _ in 0..ITERS {
        let t0 = Instant::now();
        let r = run_one_release(&mut bufs, &mut min_d);
        let elapsed_us = t0.elapsed().as_secs_f64() * 1e6;
        assert_eq!(r.total_cells_used(), 12);
        assert_eq!(r.primary.remaining_work, 0);
        assert_eq!(r.fallback.remaining_work, 0);
        times_us.push(elapsed_us);
    }
    eval.recycle(&mut bufs);
    times_us.sort_by(|a, b| a.total_cmp(b));
    let min_us = times_us[0];
    let p50_us = times_us[ITERS / 2];
    let p95_us = times_us[(ITERS * 95) / 100];
    let p99_us = times_us[(ITERS * 99) / 100];
    let max_us = times_us[ITERS - 1];
    let sg2002_p50_ms = (p50_us * 4.0) / 1000.0;
    let sg2002_p99_ms = (p99_us * 4.0) / 1000.0;
    let sg2002_max_ms = (max_us * 4.0) / 1000.0;
    println!(
        "RT_CERT_CAP_BENCH_PER_RELEASE (install+lead 8 cells + reserved fallback 4 cells = 12 cells x 256 slots x 8 joints, 8 caps + 9 keepouts, {ITERS} iters, debug_assertions={}): host min={min_us:.1}us p50={p50_us:.1}us p95={p95_us:.1}us p99={p99_us:.1}us max={max_us:.1}us | host*4 est: p50={sg2002_p50_ms:.3}ms p99={sg2002_p99_ms:.3}ms max={sg2002_max_ms:.3}ms (SG2002 budget=5.000ms)",
        cfg!(debug_assertions),
    );
    if !cfg!(debug_assertions) {
        assert!(
            sg2002_p99_ms <= 5.0,
            "G3: per-release worst-case (install+lead+fallback) host*4 p99={sg2002_p99_ms:.3}ms exceeds 5.0 ms budget"
        );
    }
}
