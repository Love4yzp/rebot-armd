use crate::chain::{ArmModel, ChainFrames, FrameRef, MAX_CHAIN_JOINTS, pair_relative_reach};
use crate::kinematics::{self as k, Correction, JointCorrection, Pose, Vec3};

const EARLIER: FrameRef = FrameRef::SegRel(1, k::IDENTITY, [0.012, -0.015, 0.01]);
const LATER: FrameRef = FrameRef::SegRel(4, k::IDENTITY, [-0.02, 0.01, 0.024]);
const EARLIER_POINT: Vec3 = [0.04, 0.011, 0.03];
const LATER_POINTS: [Vec3; 2] = [[0.04, 0.03, 0.02], [-0.025, -0.018, 0.04]];
const TCP: Vec3 = [0.053, -0.034, 0.081];

fn corrected_model(correction: &Correction) -> ArmModel {
    ArmModel::REBOT_DEV_ARM
        .with_correction(Some(correction))
        .unwrap()
}

fn capsule_reaches(model: &ArmModel) -> ([f64; MAX_CHAIN_JOINTS], [f64; MAX_CHAIN_JOINTS]) {
    let later_offset = k::norm(&LATER_POINTS[0]).max(k::norm(&LATER_POINTS[1]));
    (
        model.joint_reach_for_frame(EARLIER, k::norm(&EARLIER_POINT)),
        model.joint_reach_for_frame(LATER, later_offset),
    )
}

#[test]
fn gain_scales_only_the_corresponding_reach_entry() {
    let mut correction = [JointCorrection {
        offset_rad: 0.025,
        tilt_rad: [0.013, -0.016],
        origin_m: [0.007, -0.009, 0.002],
        ..JointCorrection::default()
    }; 6];
    let baseline = corrected_model(&correction);
    let scales = [0.05, 0.05, 0.02, 0.0, 0.04, -0.03];
    for (c, scale) in correction.iter_mut().zip(scales) {
        c.scale = scale;
    }
    let model = corrected_model(&correction);

    let (early, late) = capsule_reaches(&model);
    let (baseline_early, baseline_late) = capsule_reaches(&baseline);
    let pair = pair_relative_reach(6, Some(EARLIER), &early, Some(LATER), &late);
    let reversed_pair = pair_relative_reach(6, Some(LATER), &late, Some(EARLIER), &early);
    let baseline_pair = pair_relative_reach(
        6,
        Some(EARLIER),
        &baseline_early,
        Some(LATER),
        &baseline_late,
    );
    for (actual, geometric) in [
        (model.joint_reach(0.0), baseline.joint_reach(0.0)),
        (
            model.joint_reach_for_frame(FrameRef::End, k::norm(&TCP)),
            baseline.joint_reach_for_frame(FrameRef::End, k::norm(&TCP)),
        ),
        (early, baseline_early),
        (late, baseline_late),
        (pair, baseline_pair),
        (reversed_pair, baseline_pair),
    ] {
        for (j, (actual, geometric)) in actual.into_iter().zip(geometric).enumerate() {
            let factor = 1.0 + scales.get(j).copied().unwrap_or(0.0_f64).max(0.0);
            assert_eq!(
                actual.to_bits(),
                (geometric * factor).to_bits(),
                "joint {j}"
            );
        }
    }
    assert_eq!(pair, [0.0, 0.0, late[2], late[3], late[4], 0.0, 0.0, 0.0]);
}

#[test]
fn zero_scale_preserves_reach_bits_with_an_active_offset() {
    let nominal = ArmModel::REBOT_DEV_ARM;
    let mut correction = [JointCorrection::default(); 6];
    // The last joint's offset changes end orientation, while the axial end translation
    // and the distances from the joint origins retain their original values.
    correction[5].offset_rad = 0.125;
    let corrected = corrected_model(&correction);
    assert!(corrected.correction().is_some());
    let q = [0.0; 6];
    assert_ne!(corrected.fk(&q).r, nominal.fk(&q).r);

    for (frame, offset) in [
        (FrameRef::End, 0.0),
        (FrameRef::End, k::norm(&TCP)),
        (EARLIER, k::norm(&EARLIER_POINT)),
        (LATER, k::norm(&LATER_POINTS[0])),
        (FrameRef::SegRel(5, k::IDENTITY, [0.02, 0.0, 0.01]), 0.04),
    ] {
        assert_eq!(
            corrected
                .joint_reach_for_frame(frame, offset)
                .map(f64::to_bits),
            nominal
                .joint_reach_for_frame(frame, offset)
                .map(f64::to_bits),
            "{frame:?}, offset {offset}"
        );
    }
}

fn assert_displacement(before: Vec3, after: Vec3, bound: f64, joint: usize, point: &str) {
    let actual = k::norm(&k::sub(&after, &before));
    assert!(
        actual <= bound + 1e-12,
        "{point}, joint {joint}: actual displacement {actual:.12e} m, bound {bound:.12e} m"
    );
}

fn relative_point(frame: Pose, world: Vec3) -> Vec3 {
    k::mat_vec(&k::transpose(&frame.r), &k::sub(&world, &frame.p))
}

#[test]
fn corrected_reach_bounds_single_joint_fk_displacements() {
    let model = corrected_model(
        &[JointCorrection {
            scale: 0.05,
            offset_rad: 0.025,
            tilt_rad: [0.013, -0.016],
            origin_m: [0.007, -0.009, 0.002],
        }; 6],
    );
    let end_reach = model.joint_reach(0.0);
    let tcp_reach = model.joint_reach(k::norm(&TCP));
    let (early_reach, late_reach) = capsule_reaches(&model);
    let pair_reach = pair_relative_reach(6, Some(EARLIER), &early_reach, Some(LATER), &late_reach);

    // Seeded SplitMix64. Sample both step directions and stay inside the joint limits.
    let mut seed = 0x9527_45b2_109c_e387_u64;
    let mut sample = || {
        seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = seed;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        (((z ^ (z >> 31)) >> 40) as f32) / ((1_u32 << 24) as f32)
    };
    let angle_ranges = [2.9, 1.88, 2.4, 2.9, 1.88, 6.0];
    for _ in 0..1024 {
        let q = angle_ranges.map(|limit| (2.0 * sample() - 1.0) * limit);
        let before = model.frames_f32(&q).unwrap();
        let early_before = EARLIER.pose(&before);
        let late_before = LATER.pose(&before);
        for j in 0..6 {
            let mut stepped = q;
            stepped[j] += 0.2 * (2.0 * sample() - 1.0);
            let dq = (f64::from(stepped[j]) - f64::from(q[j])).abs();
            let after = model.frames_f32(&stepped).unwrap();
            let early_after = EARLIER.pose(&after);
            let late_after = LATER.pose(&after);
            assert_displacement(before.end.p, after.end.p, end_reach[j] * dq, j, "end");
            assert_displacement(
                before.end.transform_point(&TCP),
                after.end.transform_point(&TCP),
                tcp_reach[j] * dq,
                j,
                "TCP",
            );
            assert_displacement(
                early_before.transform_point(&EARLIER_POINT),
                early_after.transform_point(&EARLIER_POINT),
                early_reach[j] * dq,
                j,
                "earlier capsule",
            );
            for point in LATER_POINTS {
                let before_world = late_before.transform_point(&point);
                let after_world = late_after.transform_point(&point);
                assert_displacement(
                    before_world,
                    after_world,
                    late_reach[j] * dq,
                    j,
                    "later capsule",
                );
                assert_displacement(
                    relative_point(early_before, before_world),
                    relative_point(early_after, after_world),
                    pair_reach[j] * dq,
                    j,
                    "later capsule in earlier frame",
                );
            }
        }
    }
}

const J2: usize = 1;
const J5: usize = 4;
const STEP: f32 = 0.01;
const CAPSULE_FRAME: FrameRef = FrameRef::SegRel(J2, k::IDENTITY, [0.03, 0.0, 0.0]);
const CAPSULE_TIP: Vec3 = [0.06, 0.0, 0.0];

fn step_joint(model: &ArmModel, joint: usize) -> (ChainFrames, ChainFrames) {
    let mut q = [0.0; 6];
    let before = model.frames_f32(&q).unwrap();
    q[joint] = STEP;
    (before, model.frames_f32(&q).unwrap())
}

#[test]
fn tcp_reach_bounds_tight_j5_fk_displacement() {
    let mut correction = [JointCorrection::default(); 6];
    correction[J5].scale = 0.05;
    // J6's local x points nearly opposite J5's axis. This correction makes the
    // wrist nearly radial about J5. End-frame +x extends that radial lever arm.
    correction[5].origin_m = [0.03, 0.0, 0.0];
    let tcp = [0.08, 0.0, 0.0];
    let model = corrected_model(&correction);
    let (before, after) = step_joint(&model, J5);
    let reach = model.joint_reach_for_frame(FrameRef::End, k::norm(&tcp));
    assert_displacement(
        before.end.transform_point(&tcp),
        after.end.transform_point(&tcp),
        reach[J5] * f64::from(STEP),
        J5,
        "radial TCP",
    );
}

#[test]
fn capsule_reach_bounds_tight_j2_fk_displacement() {
    let mut correction = [JointCorrection::default(); 6];
    correction[J2].scale = 0.05;
    let model = corrected_model(&correction);
    let (before, after) = step_joint(&model, J2);
    // The mount and tip offsets add along one line perpendicular to J2.
    let reach = model.joint_reach_for_frame(CAPSULE_FRAME, k::norm(&CAPSULE_TIP));
    assert_displacement(
        CAPSULE_FRAME.pose(&before).transform_point(&CAPSULE_TIP),
        CAPSULE_FRAME.pose(&after).transform_point(&CAPSULE_TIP),
        reach[J2] * f64::from(STEP),
        J2,
        "radial capsule endpoint",
    );
}

#[test]
fn pair_reach_bounds_tight_j2_relative_fk_displacement() {
    let mut correction = [JointCorrection::default(); 6];
    correction[J2].scale = 0.05;
    let model = corrected_model(&correction);
    let (before, after) = step_joint(&model, J2);
    // The proximal capsule is attached to J1, so J2 moves only the distal one.
    let proximal = FrameRef::SegRel(0, k::IDENTITY, [0.0; 3]);
    let proximal_reach = model.joint_reach_for_frame(proximal, k::norm(&CAPSULE_TIP));
    let distal_reach = model.joint_reach_for_frame(CAPSULE_FRAME, k::norm(&CAPSULE_TIP));
    let reach = pair_relative_reach(
        6,
        Some(proximal),
        &proximal_reach,
        Some(CAPSULE_FRAME),
        &distal_reach,
    );
    let distal_in_proximal = |frames: &ChainFrames| {
        relative_point(
            proximal.pose(frames),
            CAPSULE_FRAME.pose(frames).transform_point(&CAPSULE_TIP),
        )
    };
    assert_displacement(
        distal_in_proximal(&before),
        distal_in_proximal(&after),
        reach[J2] * f64::from(STEP),
        J2,
        "radial capsule endpoint in proximal frame",
    );
}
