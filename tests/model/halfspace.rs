use super::*;
use crate::chain::{ChainJointSpec, ChainSpec, KinematicChain, RtSweepStack};
use crate::model::{CameraMount, KeepoutBox, LinkCapsule, WorkspacePolicy};

fn policy() -> WorkspacePolicy {
    WorkspacePolicy {
        floor_z_m: -2.0,
        box_min_m: [-2.0; 3],
        box_max_m: [2.0; 3],
        max_reach_m: None,
        check_points_end_m: vec![[0.03, -0.02, 0.05]],
        keepout_boxes: Vec::new(),
        link_capsules: Vec::new(),
        self_collision_enabled: false,
        self_collision_min_clearance_m: 0.0,
        self_collision_pairs: Vec::new(),
    }
}

fn urdf_model() -> ArmModel {
    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: "end_link".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: (1..=6).map(|i| ChainJointSpec {
            urdf_joint: format!("joint{i}"), sign: if i == 2 { -1.0 } else { 1.0 },
            offset_rad: 0.0,
        }).collect(),
    };
    let xml = include_str!("../../assets/reBot-DevArm_gripper.urdf");
    ArmModel::Chain(KinematicChain::from_urdf_str(xml, &spec).unwrap().into())
}

fn corrected_model() -> ArmModel {
    let correction = [k::JointCorrection {
        scale: 0.08,
        tilt_rad: [0.017, -0.015],
        origin_m: [0.008, -0.006, 0.002],
        offset_rad: 0.02,
    }; 6];
    ArmModel::REBOT_DEV_ARM.with_correction(Some(&correction)).unwrap()
}

fn clearances(eval: &WorkspaceEvaluator<'_>, q: &[f32]) -> k::SlotBuf {
    let mut out = eval.alloc_buf();
    eval.eval_into(q, &mut out, "test").unwrap();
    out
}

#[test]
fn directional_bound_contains_dense_fk_samples() {
    const SEGMENTS: usize = 128;
    const SUBDIVISIONS: usize = 256;
    let mut seed = 0xb75e_5591_006a_81dd_u64;
    let mut uniform = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 40) as f32 / (1 << 24) as f32
    };
    let mut ws = policy();
    ws.link_capsules = ["end_link", "link3"].map(|frame| LinkCapsule {
        id: frame.into(),
        frame: frame.into(),
        a_m: [0.025, -0.01, 0.02],
        b_m: [-0.015, 0.035, -0.03],
        radius_m: 0.01,
    }).into();
    let cam = CameraMount::default();
    for (name, model) in [
        ("nominal", ArmModel::REBOT_DEV_ARM),
        ("fix-gain", corrected_model()),
        ("urdf", urdf_model()),
    ] {
        let eval = WorkspaceEvaluator::new(&model, &ws, &cam);
        let mut maximum = f64::NEG_INFINITY;
        let mut checks = 0;
        for i in 0..SEGMENTS {
            let a: [f32; 6] = std::array::from_fn(|_| (uniform() - 0.5) * 5.0);
            let span = [0.0001, 0.002, 0.07, 0.6][i % 4];
            let b = a.map(|q| q + (uniform() - 0.5) * span);
            let step = LinearStep::new(&a, &b, 6);
            let sample = |u: f32| std::array::from_fn::<_, 6, _>(|j| a[j] + u * (b[j] - a[j]));
            for (u0, u1) in [(0.0, 1.0), (0.125, 0.375)] {
                let ca = clearances(&eval, &sample(u0));
                let cb = clearances(&eval, &sample(u1));
                let peaks: Vec<_> = (0..eval.num_geoms).flat_map(|g| {
                    let bound = step.geometry_bound(&eval, g, f64::from(u1 - u0)).unwrap();
                    let start = g * eval.slots_per_geom;
                    let ca = ca.as_slice();
                    let cb = cb.as_slice();
                    (start..start + 7).map(move |s| bound.peak(-ca[s], -cb[s]))
                }).collect();
                for sample_idx in 0..=SUBDIVISIONS {
                    let u = u0 + (u1 - u0) * sample_idx as f32 / SUBDIVISIONS as f32;
                    let c = clearances(&eval, &sample(u));
                    for (&clr, &peak) in c.as_slice().iter().zip(&peaks) {
                        let margin = -clr - peak;
                        maximum = maximum.max(margin);
                        assert!(margin <= 0.0, "{name} segment {i} u={u} margin={margin:e}");
                        checks += 1;
                    }
                }
            }
        }
        eprintln!("{name}: {SEGMENTS} segments, {checks} floor/face samples, max(true depth - bound)={maximum:.12e} m");
    }
}

#[test]
fn planar_two_joint_bound_matches_outstretched_curvature() {
    let xml = r#"<robot name="planar-two-link">
        <link name="base"/><link name="first"/><link name="second"/><link name="tip"/>
        <joint name="shoulder" type="continuous"><parent link="base"/><child link="first"/><axis xyz="0 0 1"/></joint>
        <joint name="elbow" type="continuous"><parent link="first"/><child link="second"/><origin xyz="0.5 0 0"/><axis xyz="0 0 1"/></joint>
        <joint name="tool" type="fixed"><parent link="second"/><child link="tip"/><origin xyz="0.25 0 0"/></joint>
        </robot>"#;
    let spec = ChainSpec {
        base_link: "base".into(),
        tip_link: "tip".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: ["shoulder", "elbow"].map(|name| ChainJointSpec {
            urdf_joint: name.into(),
            sign: 1.0,
            offset_rad: 0.0,
        }).into(),
    };
    let model = ArmModel::Chain(KinematicChain::from_urdf_str(xml, &spec).unwrap().into());
    let mut ws = policy();
    ws.check_points_end_m.clear();
    let cam = CameraMount::default();
    let eval = WorkspaceEvaluator::new(&model, &ws, &cam);
    let a = [-0.015_f32, -0.01];
    let b = a.map(|angle| -angle);
    let bound = LinearStep::new(&a, &b, 2).geometry_bound(&eval, 0, 1.0).unwrap();
    let [d1, d2] = std::array::from_fn(|j| f64::from(b[j]) - f64::from(a[j]));
    let exact = 0.5 * d1.powi(2) + 0.25 * (d1 + d2).powi(2);
    assert!((exact..exact + 1e-10).contains(&bound.curvature), "{exact} vs {}", bound.curvature);

    let face = 4;
    let peak = bound.peak(-clearances(&eval, &a).as_slice()[face], -clearances(&eval, &b).as_slice()[face]);
    let mut maximum = f64::NEG_INFINITY;
    for i in 0..=256 {
        let u = i as f32 / 256.0;
        let q = std::array::from_fn::<_, 2, _>(|j| a[j] + u * (b[j] - a[j]));
        maximum = maximum.max(-clearances(&eval, &q).as_slice()[face] - peak);
    }
    assert!((-1e-5..=0.0).contains(&maximum), "max(true depth - bound)={maximum:e}");
    eprintln!("planar 2R: 257 samples, max(true depth - bound)={maximum:e} m");
}

#[test]
fn distal_reach_and_proximal_travel_include_both_gains() {
    let model = corrected_model();
    let a = [0.0; 6];
    let b = [0.25, 0.125, 0.0, 0.0, 0.0, 0.0];
    let step = LinearStep::new(&a, &b, 6);
    let prepared = step.prepare(&model).unwrap();
    assert!((prepared.curvature_weights[0] - 1.08 * 0.25_f64.powi(2)).abs() < 1e-15);
    assert!((prepared.curvature_weights[1] - 1.08 * 0.125 * (2.0 * 0.25 + 0.125)).abs() < 1e-15);
    let unscaled = model.joint_reach(0.0)[0] / 1.08;
    let ws = policy();
    let cam = CameraMount::default();
    let eval = WorkspaceEvaluator::new(&model, &ws, &cam);
    let bound = step.geometry_bound(&eval, 0, 1.0).unwrap();
    assert!(bound.curvature > unscaled * 1.08_f64.powi(2) * 0.25_f64.powi(2));
}

#[test]
fn rejects_nonrigid_tip_for_directional_bound() {
    let ArmModel::Chain(mut chain) = urdf_model() else { unreachable!() };
    std::sync::Arc::make_mut(&mut chain).tip_rot[0][0] = 2.0;
    let a = [0.0; 6];
    let b = [0.1; 6];
    assert!(LinearStep::new(&a, &b, 6).prepare(&ArmModel::Chain(chain)).is_none());
}

fn sweep(eval: &WorkspaceEvaluator<'_>, a: &[f32; 6], b: &[f32; 6], cap: usize, rt: bool) -> (Result<(), String>, usize) {
    let ca = clearances(eval, a);
    let mut depths = eval.init_min_depths(&ca);
    let mut remaining = cap;
    let result = if rt {
        let mut stack = RtSweepStack::default();
        eval.sweep_linear_step_slotbuf_rt(a, b, &ca, &mut depths, &mut remaining, cap, "endpoint", "sweep", &mut stack)
            .map_err(|(_, e)| format!("{:?}", e.kind))
    } else {
        eval.sweep_linear_step(a, b, &ca, &mut depths, &mut remaining, cap, "endpoint", "sweep")
            .map_err(|(_, e)| e.detail.constraint_id.unwrap())
    };
    (result.map(|_| ()), cap - remaining)
}

#[test]
fn outer_face_retreat_passes_and_inward_or_reentry_is_refused() {
    let model = ArmModel::REBOT_DEV_ARM;
    let cam = CameraMount::default();
    let mut ws = policy();
    ws.check_points_end_m.clear();
    let mut center = [0.0, -0.8, -0.7, 0.0, 0.0, 0.0];
    // Orient joint 1 to put the end point at its maximum x along the circle.
    let p = model.fk_f32(&center).unwrap().p;
    center[0] = (-p[1].atan2(p[0])) as f32;
    let peak = model.fk_f32(&center).unwrap().p[0];
    let mut start = center;
    start[0] += 0.25;
    let mut goal = center;
    goal[0] += 0.55;
    let x0 = model.fk_f32(&start).unwrap().p[0];
    ws.box_max_m[0] = (x0 - 0.005) as f32;
    let eval = WorkspaceEvaluator::new(&model, &ws, &cam);
    let mut other_side = center;
    other_side[0] -= 0.55;
    assert!(clearances(&eval, &start).as_slice()[4] < 0.0);
    assert!(clearances(&eval, &goal).as_slice()[4] > 0.0);
    assert!(clearances(&eval, &other_side).as_slice()[4] > 0.0);
    assert!(peak - f64::from(ws.box_max_m[0]) > 0.005);
    for rt in [false, true] {
        let retreat = sweep(&eval, &start, &goal, 16, rt);
        eprintln!("outer-face rt={rt} retreat={retreat:?}");
        assert!(retreat.0.is_ok());
        assert!(sweep(&eval, &start, &center, 16, rt).0.is_err());
        assert!(sweep(&eval, &goal, &other_side, 16, rt).0.is_err());
    }
}

#[test]
fn keepout_retreat_budget_16_versus_64() {
    let model = ArmModel::REBOT_DEV_ARM;
    let cam = CameraMount::default();
    let mut ws = policy();
    ws.check_points_end_m.clear();
    let start = [0.0, -0.8, -0.7, 0.0, 0.0, 0.0];
    let mut goal = start;
    goal[0] += 0.02;
    let p0 = model.fk_f32(&start).unwrap().p.map(|v| v as f32);
    let p1 = model.fk_f32(&goal).unwrap().p.map(|v| v as f32);
    let face = (p0[1] + p1[1]) * 0.5;
    let mut lo = p0.map(|x| x - 0.1);
    let mut hi = p0.map(|x| x + 0.1);
    if p1[1] < p0[1] { lo[1] = face; } else { hi[1] = face; }
    ws.keepout_boxes.push(KeepoutBox { name: "retreat-fixture".into(), min_m: lo, max_m: hi });
    let eval = WorkspaceEvaluator::new(&model, &ws, &cam);
    let mut last = f64::NEG_INFINITY;
    for i in 0..=256 {
        let mut q = start;
        q[0] += (goal[0] - start[0]) * i as f32 / 256.0;
        let clr = clearances(&eval, &q).as_slice()[7];
        assert!(clr >= last, "legal retreat must improve clearance");
        last = clr;
    }
    assert!(last > 0.0);
    for rt in [false, true] {
        let low = sweep(&eval, &start, &goal, 16, rt);
        let high = sweep(&eval, &start, &goal, 64, rt);
        eprintln!("keep-out rt={rt} cap16={low:?} cap64={high:?}");
        assert!(low.0.as_ref().is_err_and(|e| e.contains(if rt { "BudgetExceeded" } else { "sweep_budget" })));
        assert_eq!(low.1, 16);
        assert!(high.0.is_ok());
        assert_eq!(high.1, 37);
    }
}

#[test]
fn floor_retreat_then_reentry_does_not_skip_the_clear_midpoint() {
    let xml = r#"<robot name="one-link"><link name="base"/><link name="arm"/><link name="tip"/>
        <joint name="pivot" type="continuous"><parent link="base"/><child link="arm"/><axis xyz="0 1 0"/></joint>
        <joint name="tip_fixed" type="fixed"><parent link="arm"/><child link="tip"/><origin xyz="0 0 1"/></joint>
        </robot>"#;
    let spec = ChainSpec {
        base_link: "base".into(), tip_link: "tip".into(), tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: vec![ChainJointSpec { urdf_joint: "pivot".into(), sign: 1.0, offset_rad: 0.0 }],
    };
    let model = ArmModel::Chain(KinematicChain::from_urdf_str(xml, &spec).unwrap().into());
    let mut ws = policy();
    ws.check_points_end_m.clear();
    ws.floor_z_m = 1.00006;
    let cam = CameraMount::default();
    let eval = WorkspaceEvaluator::new(&model, &ws, &cam);
    let a = [-0.019, 0.0, 0.0, 0.0, 0.0, 0.0];
    let b = [0.010, 0.0, 0.0, 0.0, 0.0, 0.0];
    let start = -clearances(&eval, &a).as_slice()[0];
    let middle = -clearances(&eval, &[-0.0045]).as_slice()[0];
    let end = -clearances(&eval, &b).as_slice()[0];
    assert!(start - end > k::WORKSPACE_EPS && middle < k::WORKSPACE_EPS && end > k::WORKSPACE_EPS);
    for rt in [false, true] {
        assert!(sweep(&eval, &a, &b, 64, rt).0.is_err());
    }
}

#[test]
fn rounded_two_joint_retreat_near_clear_threshold_stays_on_chronological_sweep() {
    // Two coaxial revolute joints with opposing (almost cancelling) travel
    // can reverse by one f32 rounding step even on an ideal monotone arc.
    let a = [1.0_f32, -0.5];
    let b = [1.00035_f32, -0.500351];
    let depth = |t: f32| {
        let q0 = a[0] + t * (b[0] - a[0]);
        let q1 = a[1] + t * (b[1] - a[1]);
        (f64::from(q0) + f64::from(q1) - 0.499899821185899).sin()
    };
    let d0 = depth(0.0);
    let d1 = depth(1.0);
    let bound = HalfspaceBound { curvature: 4.915e-7, pad: 1.3e-7 };
    assert!(depth(0.20010) < k::WORKSPACE_EPS);
    assert!(depth(0.20011) > k::WORKSPACE_EPS);
    assert!(bound.peak(d0, d1) < d0 + k::WORKSPACE_EPS);
    assert!(!bound.proves_retreat(d0, d1, k::WORKSPACE_EPS));
}
