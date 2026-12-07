use std::sync::Arc;

use crate::chain::{ArmModel, ChainGeometry, KinematicChain};
use crate::jog::{served_period_s, KinSnapshot};
use crate::kinematics::Correction;
use crate::model::{LinkCapsule, SpeedCap, WorkspacePolicy};

use super::*;

const BOOT: u64 = 0x1234;

fn so_arm101() -> ArmConfig {
    ArmConfig::from_profile_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/profiles/so_arm101.json"
    ))
    .unwrap()
}

fn keepout_box() -> KeepoutBox {
    KeepoutBox {
        name: "tray".into(),
        min_m: [0.3, 0.2, 0.0],
        max_m: [0.4, 0.3, 0.1],
    }
}

#[derive(Clone)]
struct Inputs {
    cfg: ArmConfig,
    keepout: Keepout,
    offsets: Vec<f32>,
    live_period: f64,
}

impl Inputs {
    fn new(cfg: ArmConfig) -> Self {
        let live_period = served_period_s(&cfg);
        let offsets = vec![0.0; cfg.dof];
        Self {
            cfg,
            keepout: Keepout::default(),
            offsets,
            live_period,
        }
    }

    fn hash(&self) -> u64 {
        kin_content_hash(
            &self.cfg,
            &self.keepout,
            &self.offsets,
            self.live_period.to_bits(),
            BOOT,
        )
    }

    fn json(&self) -> String {
        let (profile, runtime) = keepout_lists(&self.cfg, &self.keepout);
        let snapshot = KinSnapshot::from_config(
            &self.cfg,
            profile.iter().chain(runtime).cloned().collect(),
            self.live_period,
            self.offsets.clone(),
        )
        .unwrap();
        serde_json::to_string(&snapshot).unwrap()
    }

    fn check(&self, label: &str, mutate: impl FnOnce(&mut Self)) {
        let mut changed = self.clone();
        mutate(&mut changed);
        assert_ne!(
            self.json(),
            changed.json(),
            "{label} must change the snapshot"
        );
        assert_ne!(changed.hash(), 0, "{label} should be hashable");
        assert_ne!(self.hash(), changed.hash(), "{label} must change the hash");
    }

    fn ws(&mut self) -> &mut WorkspacePolicy {
        self.cfg.workspace.as_mut().unwrap()
    }

    fn check_geometry(&self, label: &str, mutate: impl FnOnce(&mut ChainGeometry)) {
        self.check(label, |m| {
            let mut g = m.cfg.arm_model.chain().unwrap().geometry();
            mutate(&mut g);
            m.cfg.arm_model = ArmModel::Chain(Arc::new(KinematicChain::from_geometry(&g).unwrap()));
        });
    }
}

#[test]
fn snapshot_field_mutations_change_the_kin_content_hash() {
    let mut m = Inputs::new(ArmConfig::rebot_dm());
    m.ws().keepout_boxes.push(keepout_box());
    m.keepout.profile = Some(vec![]);
    m.keepout.runtime_boxes.push(keepout_box());
    assert_ne!(m.hash(), 0);
    m.check("arm model variant and arm DOF", |x| {
        x.cfg.arm_model = so_arm101().arm_model
    });
    m.check("built-in offset and joint map", |x| {
        x.cfg.arm_model = ArmModel::rebot_dev_arm([0.01; 6])
    });
    m.check("DOF", |x| x.cfg.dof -= 1);
    m.check("gripper index and ordered arm joints", |x| {
        x.cfg.gripper_joint = Some(4)
    });
    m.check("joint names", |x| x.cfg.joint_names[0].push('_'));
    m.check("TCP offset", |x| x.cfg.tcp_offset[0] += 0.02);
    m.check("permanent tool points", |x| {
        x.cfg.permanent_tool_check_points_end_m.push([0.01; 3])
    });
    m.check("transient payload points", |x| {
        x.cfg.transient_payload_check_points_end_m.push([0.02; 3])
    });
    m.check("resolved camera tilt", |x| {
        x.cfg.camera_mount.tilt_deg += 5.0
    });
    m.check("resolved calibrated camera rotation", |x| {
        x.cfg.camera_mount.q_end_cam = Some([1.0, 0.0, 0.0, 0.0])
    });
    m.check("workspace presence", |x| x.cfg.workspace = None);
    m.check("workspace floor", |x| x.ws().floor_z_m += 0.01);
    m.check("jog floor margin", |x| x.cfg.jog.get_or_insert_with(Default::default).floor_margin_m = Some(0.015));
    m.check("workspace minimum", |x| x.ws().box_min_m[0] -= 0.01);
    m.check("workspace maximum", |x| x.ws().box_max_m[0] += 0.01);
    m.check("workspace max reach", |x| x.ws().max_reach_m = None);
    m.check("workspace check point", |x| {
        x.ws().check_points_end_m[0][1] += 0.01
    });
    m.check("workspace keep-out list", |x| {
        x.ws().keepout_boxes[0].name.push('_')
    });
    m.check("emitted keep-out name", |x| {
        x.keepout.runtime_boxes[0].name.push('_')
    });
    m.check("emitted keep-out minimum", |x| {
        x.keepout.runtime_boxes[0].min_m[0] -= 0.01
    });
    m.check("emitted keep-out maximum", |x| {
        x.keepout.runtime_boxes[0].max_m[0] += 0.01
    });
    m.check("emitted keep-out order", |x| {
        let mut different = keepout_box();
        different.name = "other".into();
        x.keepout.profile = Some(vec![different]);
    });
    m.check("workspace self-collision switch", |x| {
        x.ws().self_collision_enabled ^= true
    });
    m.check("workspace self-collision clearance", |x| {
        x.ws().self_collision_min_clearance_m += 0.01
    });
    m.check("workspace self-collision pairs", |x| {
        x.ws().self_collision_pairs.push(["a".into(), "b".into()])
    });
    let capsule_changes: [(&str, fn(&mut LinkCapsule)); 5] = [
        ("capsule id", |c| c.id.push('_')),
        ("capsule frame", |c| c.frame.push('_')),
        ("capsule endpoint A", |c| c.a_m[0] += 0.01),
        ("capsule endpoint B", |c| c.b_m[0] += 0.01),
        ("capsule radius", |c| c.radius_m += 0.01),
    ];
    for (name, mutate) in capsule_changes {
        m.check(name, |x| mutate(&mut x.ws().link_capsules[0]));
    }
    m.check("effective minimum limit", |x| {
        x.cfg.limits[0].min_position += 0.01
    });
    m.check("effective maximum limit", |x| {
        x.cfg.limits[0].max_position -= 0.01
    });
    m.check("effective driver velocity", |x| {
        x.cfg.limits[0].max_velocity = 0.01
    });
    m.check("servo velocity cap", |x| {
        x.cfg.servo_max_velocity = Some(vec![Some(0.02); x.cfg.dof])
    });
    m.check("servo lead cap", |x| x.cfg.servo_max_lead_rad += 0.01);
    m.check("served-period snapshot", |x| {
        x.live_period *= 2.0;
    });
    m.check("joint zero offsets", |x| x.offsets[3] += 0.02);
    m.check("linear cap", |x| {
        x.cfg.speed_cap = Some(SpeedCap {
            linear_mps: Some(0.12),
            ..SpeedCap::default()
        })
    });
    m.check("angular cap", |x| {
        x.cfg.speed_cap = Some(SpeedCap {
            angular_rps: Some(0.12),
            ..SpeedCap::default()
        })
    });
    m.check("jog speed scale max", |x| {
        x.cfg.jog_speed_scale_max = Some(0.5);
    });
    m.check("jog view wmax override", |x| {
        x.cfg.jog = Some(crate::jog::JogProfileConfig {
            view: crate::jog::JogViewConfig { wmax: 0.6 },
            ..Default::default()
        });
    });
    m.check("jog cart wmax override", |x| {
        x.cfg.jog = Some(crate::jog::JogProfileConfig {
            cart: crate::jog::JogCartConfig { wmax: 1.2 },
            ..Default::default()
        });
    });
    m.check("jog_lag tau_s override", |x| {
        x.cfg.jog_lag = Some(Box::new(crate::jog::JogLagPolicy {
            tau_s: vec![0.5, 0.5, 0.5, 0.15, 0.15, 0.15],
            dead_band_rad: None,
            feedback_age_s: None,
        }));
    });
    m.check("jog_lag dead_band_rad override", |x| {
        x.cfg.jog_lag = Some(Box::new(crate::jog::JogLagPolicy {
            tau_s: vec![0.7, 0.7, 0.7, 0.185, 0.185, 0.185],
            dead_band_rad: Some(vec![0.02; 6]),
            feedback_age_s: None,
        }));
    });
    m.check("jog_lag feedback_age_s override", |x| {
        x.cfg.jog_lag = Some(Box::new(crate::jog::JogLagPolicy {
            tau_s: vec![0.7, 0.7, 0.7, 0.185, 0.185, 0.185],
            dead_band_rad: None,
            feedback_age_s: Some(0.08),
        }));
    });
    m.check("damiao per-axis control_mode changes jog_lag default", |x| {
        let mit = crate::motor_mode::JointControlModeConfig::impedance(crate::motor_mode::ImpedanceLimits::damiao_default());
        x.cfg.control_mode = Some(vec![None, None, None, Some(mit), None, None, None]);
    });

    let mut correction = Correction::default();
    correction[0].offset_rad = 0.01;
    m.check("built-in correction present", |x| {
        x.cfg.arm_model = x.cfg.arm_model.with_correction(Some(&correction)).unwrap()
    });
    m.cfg.arm_model = m.cfg.arm_model.with_correction(Some(&correction)).unwrap();
    let correction_changes: [(&str, fn(&mut crate::kinematics::JointCorrection)); 4] = [
        ("correction offset", |c| c.offset_rad += 0.01),
        ("correction scale", |c| c.scale += 0.01),
        ("correction tilt", |c| c.tilt_rad[1] += 0.01),
        ("correction origin", |c| c.origin_m[2] += 0.01),
    ];
    for (name, mutate) in correction_changes {
        m.check(name, |x| {
            let mut c = correction;
            mutate(&mut c[5]);
            x.cfg.arm_model = x.cfg.arm_model.with_correction(Some(&c)).unwrap();
        });
    }
}

#[test]
fn chain_geometry_mutations_change_the_kin_content_hash() {
    let m = Inputs::new(so_arm101());
    let g = m.cfg.arm_model.chain().unwrap().geometry();
    let mut round_trip = m.clone();
    round_trip.cfg.arm_model =
        ArmModel::Chain(Arc::new(KinematicChain::from_geometry(&g).unwrap()));
    assert_eq!(m.json(), round_trip.json());
    assert_eq!(
        m.hash(),
        round_trip.hash(),
        "both constructors must cache the same digest"
    );
    m.check_geometry("robot name", |g| g.robot.push('_'));
    m.check_geometry("base link", |g| g.base_link.push('_'));
    m.check_geometry("tip link", |g| g.tip_link.push('_'));
    m.check_geometry("joint name", |g| g.joints[0].name.push('_'));
    m.check_geometry("joint origin rotation", |g| g.joints[0].pre_r[0][0] += 0.01);
    m.check_geometry("joint origin position", |g| g.joints[0].pre_p[0] += 0.01);
    m.check_geometry("joint axis", |g| g.joints[0].axis = [-1.0, 0.0, 0.0]);
    m.check_geometry("joint mapping sign", |g| g.joints[0].sign *= -1.0);
    m.check_geometry("joint mapping offset", |g| g.joints[0].offset_rad += 0.01);
    m.check_geometry("tip rotation", |g| g.tip_r[0][0] += 0.01);
    m.check_geometry("tip position", |g| g.tip_p[0] += 0.01);
    m.check_geometry("canonical end frame rotation", |g| g.tip_rot[0][0] += 0.01);
    m.check_geometry("canonical end frame flag", |g| {
        g.canonical_end_frame ^= true
    });
    assert!(!g.link_frames.is_empty(), "so_arm101 should export URDF link frames");
    m.check_geometry("link frame name", |g| g.link_frames[0].name.push('_'));
    m.check_geometry("link frame segment", |g| {
        g.link_frames[0].seg = usize::from(g.link_frames[0].seg == 0);
    });
    m.check_geometry("link frame rotation", |g| g.link_frames[0].r[0][0] += 0.01);
    m.check_geometry("link frame position", |g| g.link_frames[0].p[0] += 0.01);
    m.check_geometry("oversized link frame name uses cached digest", |g| {
        g.link_frames[0].name = "link".repeat(MAX_LABEL_BYTES + 1);
    });
}

#[test]
fn boot_and_live_period_change_hash_but_home_probe_does_not() {
    let mut m = Inputs::new(ArmConfig::rebot_dm());
    let original = m.hash();
    let json = m.json();
    assert_ne!(
        original,
        kin_content_hash(
            &m.cfg,
            &m.keepout,
            &m.offsets,
            m.live_period.to_bits(),
            BOOT + 1
        )
    );
    m.cfg.home_positions[0] += 0.01;
    assert_eq!(m.json(), json);
    assert_eq!(m.hash(), original);
    m.live_period *= 2.0;
    assert_ne!(m.json(), json);
    assert_ne!(m.hash(), original);
}

#[test]
fn oversized_immutable_inputs_are_hashable_after_startup_preparation() {
    let mut m = Inputs::new(ArmConfig::rebot_dm());
    let original = m.hash();
    assert_ne!(original, 0);
    m.cfg.joint_names[0] = "j".repeat(MAX_LABEL_BYTES + 1);
    m.ws().link_capsules[0].frame = "frame".repeat(MAX_LABEL_BYTES + 1);
    m.cfg.permanent_tool_check_points_end_m = vec![[0.0; 3]; MAX_POINTS_PER_LAYER + 1];
    assert_eq!(
        m.hash(),
        0,
        "owner must prepare oversized startup input before hashing"
    );
    prepare_jog_bulk_digest(&mut m.cfg);
    let prepared = m.hash();
    assert_ne!(prepared, 0);
    assert_ne!(prepared, original);
    m.check("floor with prehashed immutable inputs", |x| {
        x.ws().floor_z_m += 0.01
    });
    m.cfg.permanent_tool_check_points_end_m[MAX_POINTS_PER_LAYER][0] += 0.01;
    prepare_jog_bulk_digest(&mut m.cfg);
    assert_ne!(m.hash(), prepared);
}

#[test]
#[ignore = "manual host timing"]
fn content_hash_host_timing() {
    use std::hint::black_box;
    use std::time::Instant;

    let iterations = 100_000;
    for (label, cfg) in [
        ("B601-DM", ArmConfig::rebot_dm()),
        ("SO-ARM101", so_arm101()),
    ] {
        let m = Inputs::new(cfg);
        assert_ne!(m.hash(), 0);
        let started = Instant::now();
        for _ in 0..iterations {
            black_box(black_box(&m).hash());
        }
        let ns = started.elapsed().as_secs_f64() * 1e9 / f64::from(iterations);
        eprintln!("{label} kin_content_hash: {ns:.1} ns/call ({iterations} calls)");
    }
}
