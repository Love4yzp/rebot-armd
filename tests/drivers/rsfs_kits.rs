//! Validation tests for RobStride (`rebot_b601_rs`) and FashionStar (`star_arm102`)
//! profiles, kit symlinks, placeholder URDF, and `doc_based_unqualified` / measurement notices.

use std::path::PathBuf;

use armd::chain::{ChainJointSpec, ChainSpec, KinematicChain};
use armd::model::VendorBinding;
use armd::ArmConfig;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn robstride_profile_and_kit_keep_unqualified_and_measurement_placeholders() {
    let profile_path = repo_root().join("profiles/rebot_b601_rs.json");
    let kit_link = repo_root().join("kits/robstride/profile/rebot_b601_rs.json");
    assert!(
        std::fs::symlink_metadata(&kit_link)
            .unwrap()
            .file_type()
            .is_symlink(),
        "kits/robstride/profile/rebot_b601_rs.json should symlink to profiles/rebot_b601_rs.json"
    );

    for path in [&profile_path, &kit_link] {
        let mut cfg = ArmConfig::from_profile_file(path).unwrap();
        cfg.validate().unwrap();
        assert_eq!(cfg.dof, 6);
        assert_eq!(cfg.infer_vendor_binding(), Some(VendorBinding::RobStride));
        cfg.validate_step1_driver_parity("rebot-rs").unwrap();
        assert!(
            cfg.resting_pose.is_none(),
            "resting_pose must stay unset until measured on hardware"
        );
        let hw = cfg.hardware.as_ref().expect("hardware notice block");
        assert!(!hw.physical_estop);
        let notes = hw.notes.as_deref().expect("hardware.notes");
        assert!(notes.iter().any(|n| n.contains("doc_based_unqualified")));
        assert!(notes
            .iter()
            .any(|n| n.to_ascii_lowercase().contains("measure before motion")));
    }

    let raw: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&profile_path).unwrap()).unwrap();
    assert_eq!(raw["_qualification_status"], "doc_based_unqualified");
    for key in ["limits", "signs", "zeros", "clearance", "resting_pose"] {
        let val = raw["_measure_before_motion"][key]
            .as_str()
            .unwrap_or_else(|| panic!("missing _measure_before_motion.{key}"));
        assert!(
            val.contains("measure before motion"),
            "_measure_before_motion.{key} should warn to measure before motion: {val}"
        );
    }
}

#[test]
fn fashionstar_profile_and_kit_keep_unqualified_and_measurement_placeholders() {
    let profile_path = repo_root().join("profiles/star_arm102.json");
    let kit_link = repo_root().join("kits/fashionstar/profile/star_arm102.json");
    assert!(
        std::fs::symlink_metadata(&kit_link)
            .unwrap()
            .file_type()
            .is_symlink(),
        "kits/fashionstar/profile/star_arm102.json should symlink to profiles/star_arm102.json"
    );

    for path in [&profile_path, &kit_link] {
        let mut cfg = ArmConfig::from_profile_file(path).unwrap();
        cfg.validate().unwrap();
        assert_eq!(cfg.dof, 6);
        assert_eq!(cfg.infer_vendor_binding(), Some(VendorBinding::FashionStar));
        cfg.validate_step1_driver_parity("fashionstar").unwrap();
        cfg.validate_step1_driver_parity("star-arm102").unwrap();
        assert!(cfg.kinematics.is_none(), "kinematics stays off until URDF is measured");
        assert!(cfg.gravity_model.is_none(), "gravity_model stays off until inertials are measured");
        assert!(cfg.workspace.is_none(), "workspace stays off until clearances are measured");
        assert!(cfg.resting_pose.is_none(), "resting_pose stays off until measured on hardware");
        let hw = cfg.hardware.as_ref().expect("hardware notice block");
        assert!(!hw.physical_estop);
        let notes = hw.notes.as_deref().expect("hardware.notes");
        assert!(notes.iter().any(|n| n.contains("doc_based_unqualified")));
        assert!(notes
            .iter()
            .any(|n| n.to_ascii_lowercase().contains("measure before motion")));
    }

    let raw: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&profile_path).unwrap()).unwrap();
    assert_eq!(raw["_qualification_status"], "doc_based_unqualified");
    for key in ["limits", "signs", "zeros", "clearance", "urdf", "resting_pose"] {
        let val = raw["_measure_before_motion"][key]
            .as_str()
            .unwrap_or_else(|| panic!("missing _measure_before_motion.{key}"));
        assert!(
            val.contains("measure before motion"),
            "_measure_before_motion.{key} should warn to measure before motion: {val}"
        );
    }
}

#[test]
fn fashionstar_placeholder_urdf_parses_and_builds_six_dof_chain() {
    let urdf_path = repo_root().join("kits/fashionstar/profile/star_arm102.placeholder.urdf");
    let text = std::fs::read_to_string(&urdf_path).unwrap();
    assert!(text.contains("PLACEHOLDER URDF"));
    assert!(text.contains("MEASURE BEFORE MOTION"));
    assert!(text.contains("doc_based_unqualified"));

    let parsed = armd::urdf::parse(&text).unwrap();
    assert_eq!(parsed.name, "star_arm102_placeholder");
    assert_eq!(parsed.links.len(), 8);
    assert_eq!(parsed.joints.len(), 7);

    let spec = ChainSpec {
        base_link: "base_link".into(),
        tip_link: "tool_link".into(),
        tip_rpy_rad: [0.0; 3],
        canonical_end_frame: false,
        joints: (1..=6)
            .map(|i| ChainJointSpec {
                urdf_joint: format!("joint{i}"),
                sign: 1.0,
                offset_rad: 0.0,
            })
            .collect(),
    };
    let chain = KinematicChain::from_urdf_str(&text, &spec).unwrap();
    assert_eq!(chain.dof(), 6);
    assert!(chain.moving_mass() > 0.0);
    let pose = chain.fk(&[0.0; 6]);
    assert!(pose.p.iter().all(|v| v.is_finite()));
}

#[test]
fn vendor_kit_readmes_and_bringup_docs_keep_unqualified_and_checklist_sections() {
    for rel in [
        "kits/robstride/README.md",
        "kits/fashionstar/README.md",
        "docs/rs_fs_bringup.md",
        "docs/rs_fs_bringup.zh-CN.md",
    ] {
        let content = std::fs::read_to_string(repo_root().join(rel)).unwrap();
        assert!(
            content.contains("doc_based_unqualified"),
            "{rel} must keep doc_based_unqualified notice"
        );
    }
    for rel in ["kits/robstride/README.md", "kits/fashionstar/README.md"] {
        let content = std::fs::read_to_string(repo_root().join(rel)).unwrap();
        for heading in ["## Wiring", "## Power", "## ID Setup", "## First Power-On Checklist", "Stage A: Bench", "Stage B: Assembled Arm"] {
            assert!(content.contains(heading), "{rel} missing section '{heading}'");
        }
    }
}

#[test]
fn single_actuator_bench_profiles_validate_and_match_transport_fields() {
    // 1. RobStride 1-axis bench profile
    let rs_bench_path = repo_root().join("profiles/rebot_b601_rs_bench1.json");
    let mut rs_bench = ArmConfig::from_profile_file(&rs_bench_path).unwrap();
    rs_bench.validate().unwrap();
    assert_eq!(rs_bench.profile_id.as_deref(), Some("rebot_b601_rs_bench1"));
    assert_eq!(rs_bench.dof, 1);
    assert_eq!(rs_bench.infer_vendor_binding(), Some(VendorBinding::RobStride));
    rs_bench.validate_step1_driver_parity("rebot-rs").unwrap();
    assert!(rs_bench.resting_pose.is_none());
    let rs6 = ArmConfig::from_profile_file(repo_root().join("profiles/rebot_b601_rs.json")).unwrap();
    assert_eq!(rs6.dof, 6);
    assert_eq!(rs_bench.robstride.as_ref().unwrap().host_id, rs6.robstride.as_ref().unwrap().host_id);
    assert_eq!(rs_bench.robstride.as_ref().unwrap().joints.len(), 1);
    assert_eq!(rs_bench.robstride.as_ref().unwrap().joints[0].motor_id, 127);

    // 2. FashionStar 1-axis bench profile
    let fs_bench_path = repo_root().join("profiles/star_arm102_bench1.json");
    let mut fs_bench = ArmConfig::from_profile_file(&fs_bench_path).unwrap();
    fs_bench.validate().unwrap();
    assert_eq!(fs_bench.profile_id.as_deref(), Some("star_arm102_bench1"));
    assert_eq!(fs_bench.dof, 1);
    assert_eq!(fs_bench.infer_vendor_binding(), Some(VendorBinding::FashionStar));
    fs_bench.validate_step1_driver_parity("fashionstar").unwrap();
    fs_bench.validate_step1_driver_parity("star-arm102").unwrap();
    assert!(fs_bench.resting_pose.is_none());
    let fs6 = ArmConfig::from_profile_file(repo_root().join("profiles/star_arm102.json")).unwrap();
    assert_eq!(fs6.dof, 6);
    let fs_b_cfg = fs_bench.fashionstar.as_ref().unwrap();
    let fs_6_cfg = fs6.fashionstar.as_ref().unwrap();
    assert_eq!(fs_b_cfg.port, fs_6_cfg.port);
    assert_eq!(fs_b_cfg.baud_rate, fs_6_cfg.baud_rate);
    assert_eq!(fs_b_cfg.half_duplex, fs_6_cfg.half_duplex);
    assert_eq!(fs_b_cfg.status_poll, fs_6_cfg.status_poll);
    assert!(fs_b_cfg.model_check.is_none());
    assert_eq!(fs_b_cfg.joints.len(), 1);
    assert_eq!(fs_b_cfg.joints[0].servo_id, 1);

    // 3. Packaging scripts stage and verify both single-actuator bench1 profiles in the deb.
    let stage_sh = std::fs::read_to_string(repo_root().join("scripts/stage_model_assets.sh")).unwrap();
    let build_sh = std::fs::read_to_string(repo_root().join("scripts/build_deb.sh")).unwrap();
    for rel in ["rebot_b601_rs_bench1.json", "star_arm102_bench1.json"] {
        assert!(stage_sh.contains(rel), "scripts/stage_model_assets.sh must stage {rel}");
        assert!(build_sh.contains(rel), "scripts/build_deb.sh must verify {rel}");
    }
}
