use super::*;

#[test]
fn built_in_in_memory_model_uses_motor_offsets() {
    let mut config = ArmConfig::rebot_dm();
    config.model_offsets_rad = None;
    config.init_arm_model_in_memory(None).unwrap();
    let map = config.arm_model.joint_map();
    assert_eq!(map[5].offset_rad, 0.0);
    let default_pose = ArmConfig::rebot_dm().arm_model.fk(&[0.0; 6]);
    assert_eq!(config.arm_model.fk(&[0.0; 6]), default_pose);
}

#[test]
fn urdf_in_memory_validates_checksum_and_preserves_model_on_failure() {
    let mut config: ArmConfig =
        serde_json::from_str(include_str!("../../profiles/so_arm101.json")).unwrap();
    let xml = include_str!("../../assets/so101_new_calib.urdf");
    config.init_arm_model_in_memory(Some(xml)).unwrap();
    assert_eq!(config.arm_dof(), 5);
    let before = config.arm_model.fk(&[0.0; 6]);
    config.urdf_sha256 = Some("0".repeat(64));
    assert!(config
        .init_arm_model_in_memory(Some(xml))
        .unwrap_err()
        .contains("sha256"));
    assert_eq!(config.arm_model.fk(&[0.0; 6]), before);
}

#[cfg(not(target_arch = "wasm32"))]
#[test]
fn native_and_in_memory_profile_models_are_identical() {
    let profile = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("profiles/so_arm101.json");
    let native = ArmConfig::from_profile_file(profile).unwrap();
    let mut memory: ArmConfig =
        serde_json::from_str(include_str!("../../profiles/so_arm101.json")).unwrap();
    memory
        .init_arm_model_in_memory(Some(include_str!("../../assets/so101_new_calib.urdf")))
        .unwrap();
    assert_eq!(native.arm_model.joint_map(), memory.arm_model.joint_map());
    assert_eq!(native.arm_model.chain(), memory.arm_model.chain());
    assert_eq!(
        native.arm_model.fk(&[0.2, -0.3, 0.4, 0.1, -0.2, 0.0]),
        memory.arm_model.fk(&[0.2, -0.3, 0.4, 0.1, -0.2, 0.0])
    );
}
