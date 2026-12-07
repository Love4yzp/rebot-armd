//! Offline replay of the far banana detection from the calibrated B601-DM at r2s_scan.

use std::sync::Arc;

use armd::api::proxy::DetectorUpstream;
use armd::grasp::{self, GraspSetup, HttpDetectionSource};
use armd::grasp_select::{Work, admission, candidates, snapshot};
use armd::kinematics::{self, JointCorrection};
use armd::{ArmConfig, ArmSupervisor, SupervisorInner, motion};
use serde_json::{Value, json};

const SCAN: [f32; 7] = [
    -0.17891216,
    -1.2943468,
    -2.1057453,
    1.5453577,
    -0.322_346_7,
    -0.321_965_22,
    -0.00038147,
];

async fn fixture() -> Arc<ArmSupervisor> {
    let mut config =
        ArmConfig::from_profile_file("kits/recamera-b601dm/profile/rebot-b601dm.json").unwrap();
    config.camera_mount.tilt_deg = -36.995_34;
    config.camera_mount.offset_m = Some([-0.076_939_66, 0.005_015_814_7, 0.068_918_69]);
    config.camera_mount.q_end_cam = Some([
        0.3046742640999801,
        -0.6364661370609692,
        0.6289449528719083,
        -0.32636282788757687,
    ]);
    let setup = GraspSetup {
        table_z_m: 0.0098,
        camera_tilt_deg: -36.995338439941406,
        fx_px: 803.844739372464,
        fy_px: 802.1144666949867,
        cx_px: Some(320.4257478810317),
        cy_px: Some(184.86272217707705),
        phase_timeout_s: 25.0,
        ..GraspSetup::default()
    };
    let zero = JointCorrection::default();
    let correction = [
        zero,
        JointCorrection {
            offset_rad: 0.022640218347280937,
            scale: 0.018909738512459664,
            tilt_rad: [-0.013246711113889306, 0.0],
            ..zero
        },
        JointCorrection {
            offset_rad: 0.010016918929479549,
            ..zero
        },
        JointCorrection {
            offset_rad: 0.02470332291804993,
            ..zero
        },
        JointCorrection {
            offset_rad: -0.04584914474685318,
            ..zero
        },
        zero,
    ];
    let supervisor = Arc::new(ArmSupervisor::new(config));
    {
        let mut inner = supervisor.inner().write().await;
        inner.lease_enabled = false;
        inner.set_kinematics_correction(Some(&correction)).unwrap();
        let stamp = inner.current_admission_stamp();
        inner
            .check_admission(stamp)
            .and_then(SupervisorInner::enable_torque)
            .unwrap();
        inner.commanded_positions = SCAN.to_vec();
        inner.measured_positions = SCAN.to_vec();
        inner.target_positions = SCAN.to_vec();
        inner.set_grasp_setup(setup);
    }
    supervisor
}

fn banana_request() -> Value {
    let (cx, cy) = (0.529, 0.3465);
    json!({
        "label": "banana",
        "box_norm": [cx - 0.05, cy - 0.125, cx + 0.05, cy + 0.125],
        "dry_run": true,
    })
}

fn unused_detector() -> HttpDetectionSource {
    // An untasked dry-run uses request evidence only and never contacts this provider.
    HttpDetectionSource {
        upstream: DetectorUpstream::parse("http://127.0.0.1:1").unwrap(),
        image_size_px: [640.0, 360.0],
    }
}

#[tokio::test]
async fn dm_far_banana_from_r2s_scan_is_reachable() {
    let supervisor = fixture().await;
    let body = banana_request();
    let dry_run = grasp::dry_run_task(&supervisor, &unused_detector(), &body).await;
    let fields = dry_run.fields();
    assert!(dry_run.reachable, "{fields:?}");
    let tilt = fields["tool_tilt_deg"].as_f64().unwrap();
    assert!(tilt > 0.0 && tilt <= 20.0, "{fields:?}");

    let pending = {
        let inner = supervisor.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            inner.current_admission_stamp(),
            std::time::Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        grasp::prepare_from_snapshot(&snap, &body, snap.owner.authority.epoch).unwrap()
    };
    let snap = &pending.shared.as_ref().unwrap().snapshot;
    let vertical = grasp::top_down_pose(
        &snap.input,
        &snap.setup,
        &snap.cam,
        &snap.envelope,
        &snap.box_norm,
    )
    .unwrap();
    let route = admission::plan_legacy_top_down(snap, None, &mut Work::default())
        .route
        .unwrap();
    let (lo, hi) = motion::ik_search_bounds(&snap.input.limits, 6).unwrap();
    let q_deg = |q: [f64; 6]| q.map(f64::to_degrees);
    println!(
        "DM banana dry-run reachable={} tool_tilt_deg={tilt} pregrasp_joints_deg={:?} grasp_joints_deg={:?} joint_2_ik_bounds_deg=[{:.3}, {:.3}]",
        dry_run.reachable,
        q_deg(route.q_tool),
        q_deg(route.q_grasp),
        lo[1].to_degrees(),
        hi[1].to_degrees(),
    );
    for q in [route.q_tool, route.q_grasp] {
        for (index, value) in q.into_iter().enumerate() {
            assert!(
                (lo[index]..=hi[index]).contains(&value),
                "joint {}: {value}",
                index + 1
            );
        }
    }
    assert_eq!(route.td.grasp.p, vertical.grasp.p);
    let axis = kinematics::column(&route.td.grasp.r, 0);
    let delta = kinematics::sub(&route.td.grasp.p, &route.td.tool.p);
    assert!(kinematics::norm(&kinematics::sub(&kinematics::unit(&delta), &axis)) < 1e-9);
    assert!(kinematics::dot(&axis, &[vertical.grasp.p[0], vertical.grasp.p[1], 0.0]) > 0.0);

    let mut angled = body.clone();
    angled["box_norm"] = json!([0.519, 0.3065, 0.539, 0.3865]);
    angled["evidence"] = json!({"angle_deg": -75.0, "angle_conf": 0.74});
    let pending = {
        let inner = supervisor.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            inner.current_admission_stamp(),
            std::time::Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        grasp::prepare_from_snapshot(&snap, &angled, snap.owner.authority.epoch).unwrap()
    };
    let snap = &pending.shared.as_ref().unwrap().snapshot;
    let angle_route = admission::plan_legacy_top_down(snap, None, &mut Work::default())
        .route
        .unwrap();
    let target = snapshot::target(snap).unwrap();
    let long = [target.axis[0], target.axis[1], 0.0];
    let jaw = kinematics::column(&angle_route.grasp_r, 1);
    assert!(kinematics::dot(&jaw, &long).abs() < 1e-6);
    assert!((angle_route.q_grasp[5] - route.q_grasp[5]).abs() > 0.05);
    assert!((lo[5]..=hi[5]).contains(&angle_route.q_grasp[5]));
    println!(
        "DM banana angle replay: tilt={} J6={:.3}°",
        angle_route.tool_tilt_deg,
        angle_route.q_grasp[5].to_degrees()
    );

    let mut near = body;
    near["box_norm"] = json!([0.479, 0.4365, 0.579, 0.5565]);
    let near = grasp::dry_run_task(&supervisor, &unused_detector(), &near).await;
    assert!(near.reachable, "{:?}", near.fields());
    assert_eq!(near.fields()["tool_tilt_deg"].as_f64(), Some(0.0));
}

#[tokio::test]
async fn dm_far_banana_without_tilt_names_transition_limit() {
    let supervisor = fixture().await;
    let mut body = banana_request();
    body["overrides"] = json!({"max_tool_tilt_deg": 0});
    let detector = unused_detector();
    let dry_run = grasp::dry_run_task(&supervisor, &detector, &body).await;
    println!("DM banana with tilt disabled: {:?}", dry_run.fields());
    assert!(!dry_run.reachable);
    assert_eq!(dry_run.code.as_deref(), Some("IK_UNREACHABLE"));
    assert_eq!(dry_run.fields()["failing_phase"], "transition");
    let message = dry_run.message.as_deref().unwrap();
    assert!(
        message.contains("joint_2") && message.contains("transition"),
        "{message}"
    );

    body["strategy"] = json!("adaptive");
    let adaptive = grasp::dry_run_task(&supervisor, &detector, &body).await;
    let fields = adaptive.fields();
    let pending = {
        let inner = supervisor.inner().read().await;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::from_inner(
            &inner,
            inner.current_admission_stamp(),
            std::time::Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        );
        grasp::prepare_from_snapshot(&snap, &body, snap.owner.authority.epoch).unwrap()
    };
    let snapshot = &pending.adaptive.as_ref().unwrap().snapshot;
    let target = snapshot::target(snapshot).unwrap();
    let (chords, _) = candidates::chords(&target, &snapshot.tool);
    let (survivors, rejected) = candidates::hypotheses(
        snapshot,
        &target,
        &chords,
        &mut candidates::CheapStats::default(),
    );
    assert!(!adaptive.reachable);
    assert_eq!(fields["search"]["generated"], 320);
    assert!(survivors.is_empty());
    for tilt_deg in [30.0, 50.0] {
        let mut reasons = std::collections::BTreeMap::new();
        for (hypothesis, rejection) in &rejected {
            if hypothesis.class == candidates::DirClass::Outward && hypothesis.tilt_deg == tilt_deg
            {
                *reasons
                    .entry((&rejection.phase, &rejection.code))
                    .or_insert(0) += 1;
            }
        }
        println!("DM banana adaptive outward {tilt_deg}° rejected before IK: {reasons:?}");
        assert_eq!(reasons.values().sum::<usize>(), 32);
    }
}
