//! Local WS transactions with the mock vision service and real backup files.
use super::*;
use armd::joint_zero::JointZero;
use std::fs;

const RESTORE: &str = "/api/v1/calibration/restore";
const APPLY: &str = "/api/v1/calibration/apply";
const OFFSETS: [f32; 7] = [0.0, 0.125, 0.0, 0.0, 0.0, 0.0, 0.0];

fn read(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

async fn snapshot(r: &Rig) -> Value {
    let cfg = r.sup.published_config().await.unwrap();
    assert!(!cfg.calibration_busy);
    json!({
        "puts": r.mock.lock().unwrap().puts,
        "live_calibration": cfg.calibration,
        "live_setup": cfg.config.grasp,
        "live_mount": cfg.config.camera_mount,
        "setup_revision": cfg.grasp_setup_revision,
        "live_offsets": cfg.joint_zero_offsets,
        "revision": cfg.calibration_revision,
        "calibration_bytes": fs::read(&r.deps.path).ok(),
        "setup_bytes": fs::read(r.deps.setup_path.as_ref().unwrap()).ok(),
        "entries": backups(r),
        "backups": calibration::list_backups(&r.deps),
    })
}

async fn reject(r: &mut Rig, path: &str, body: Value, code: &str) {
    // Fast rejects never reach reply_for's 300 ms heartbeat. Keep the same
    // lease across a sequence of invalid requests and the successful retry.
    common::send(
        &mut r.ws,
        json!({"type":"heartbeat","generation":r.generation,"epoch_id":r.epoch}),
    )
    .await;
    let state = snapshot(r).await;
    let fx = mock_fx(r);
    let reply = cmd(r, path, body).await;
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(reply["code"], code, "{reply}");
    assert_eq!(mock_fx(r), fx);
    assert_eq!(snapshot(r).await, state);
}

async fn apply(r: &mut Rig) -> PathBuf {
    let ack = cmd(r, APPLY, apply_body(false)).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    PathBuf::from(ack["backup"].as_str().unwrap())
}

fn request(dir: &Path) -> Value {
    json!({"backup":dir.file_name().unwrap().to_str().unwrap()})
}

async fn restore(r: &mut Rig, dir: &Path) {
    let ack = cmd(r, RESTORE, request(dir)).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
}

async fn install_nonzero(r: &mut Rig) {
    let dir = r.deps.backup_dir.join("nonzero");
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join("manifest.json"), r#"{"reason":"software_zero"}"#).unwrap();
    fs::write(
        dir.join("calibration.json"),
        json!({"joint_zero":JointZero::new(&OFFSETS,"software","rest")}).to_string(),
    )
    .unwrap();
    let ack = cmd(r, armd::motor_zero::RESTORE_PATH, request(&dir)).await;
    assert_eq!(ack["offsets_after"], json!(OFFSETS), "{ack}");
}

#[tokio::test]
async fn camera_archive_compares_live_offsets_before_publish_and_keeps_live_zero_on_restore() {
    let mut r = rig().await;
    let bad = json!({"joint_zero":JointZero::new(&OFFSETS,"software","rest")});
    fs::write(&r.deps.path, bad.to_string()).unwrap();
    reject(&mut r, APPLY, apply_body(false), "PERSIST_FAILED").await;
    assert_eq!(backups(&r), 0);
    fs::remove_file(&r.deps.path).unwrap();
    apply(&mut r).await;
    let old = apply(&mut r).await;
    assert_eq!(
        read(&old.join("manifest.json"))["joint_zero_offsets"],
        json!(vec![0.0; 7])
    );
    install_nonzero(&mut r).await;
    let live = fs::read(&r.deps.path).unwrap();
    fs::remove_file(&r.deps.path).unwrap();
    reject(&mut r, APPLY, apply_body(false), "PERSIST_FAILED").await;
    reject(&mut r, RESTORE, request(&old), "PERSIST_FAILED").await;
    fs::write(&r.deps.path, live).unwrap();
    restore(&mut r, &old).await;
    assert_eq!(
        r.sup.published_config().await.unwrap().joint_zero_offsets,
        OFFSETS
    );
    let after: CalibrationFile = serde_json::from_slice(&fs::read(&r.deps.path).unwrap()).unwrap();
    assert_eq!(after.joint_zero.unwrap().offsets(), OFFSETS);
    let restarted = ArmSupervisor::new(ArmConfig::rebot_dm());
    calibration::load_into(&restarted, &r.deps.path, None)
        .await
        .unwrap();
    let inner = restarted.inner().read().await;
    assert!(inner.calibration_load_error.is_none());
    assert_eq!(inner.joint_zero_offsets.as_slice(), OFFSETS);
    assert!(inner.calibration.as_ref().unwrap().has_camera());
    drop(inner);
    let current = apply(&mut r).await;
    assert_eq!(
        read(&current.join("manifest.json"))["joint_zero_offsets"],
        json!(OFFSETS)
    );
    restore(&mut r, &current).await;
}

#[tokio::test]
async fn camera_restore_rejects_conflicts_missing_and_duplicate_inputs_before_vision_put() {
    let mut r = rig().await;
    apply(&mut r).await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let original = read(&path);
    let body = request(&dir);
    for name in [
        "calibration.json",
        "grasp_setup.json",
        "vision_intrinsics.json",
    ] {
        let file = dir.join(name);
        let good = fs::read(&file).unwrap();
        fs::remove_file(&file).unwrap();
        reject(&mut r, RESTORE, body.clone(), "BACKUP_NOT_FOUND").await;
        for bad in ["{", "[]", r#"{"a":1,"a":2}"#] {
            fs::write(&file, bad).unwrap();
            reject(&mut r, RESTORE, body.clone(), "INVALID_COMMAND").await;
        }
        fs::write(&file, good).unwrap();
    }
    let mut damaged = original.clone();
    damaged["calibration"]["joint_zero"] = json!(JointZero::new(&OFFSETS, "software", "rest"));
    let mut nested = original.clone();
    nested["calibration"]["joint_zero"] = json!([]);
    let mut bad_shape = original.clone();
    bad_shape["grasp_setup"] = json!([]);
    let mut wrong_zero = original.clone();
    wrong_zero["joint_zero_offsets"] = json!(OFFSETS);
    let mut bad_files = original.clone();
    bad_files["files"] = json!(["manifest.json", true]);
    let mut bad_tool = original.clone();
    bad_tool["tool_id"] = json!(false);
    let mut bad_digest = original.clone();
    bad_digest["tool_config_digest"] = json!(123);
    for value in [
        damaged, nested, bad_shape, wrong_zero, bad_files, bad_tool, bad_digest,
    ] {
        fs::write(&path, value.to_string()).unwrap();
        reject(&mut r, RESTORE, body.clone(), "INVALID_COMMAND").await;
    }
    for raw in [
        original.to_string().replacen('{', r#"{"files":[],"#, 1),
        original.to_string().replacen(
            r#""calibration":{"#,
            r#""calibration":{"table_z_m":0.0,"#,
            1,
        ),
        original
            .to_string()
            .replacen(r#""grasp_setup":{"#, r#""grasp_setup":{"fx_px":600,"#, 1),
    ] {
        assert_ne!(raw, original.to_string());
        fs::write(&path, raw).unwrap();
        reject(&mut r, RESTORE, body.clone(), "INVALID_COMMAND").await;
    }
    fs::write(path, original.to_string()).unwrap();
    restore(&mut r, &dir).await;
}

#[tokio::test]
async fn camera_restore_legacy_partial_setup_and_tool_authority() {
    let mut r = rig().await;
    apply(&mut r).await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let setup = dir.join("grasp_setup.json");
    let body = request(&dir);
    let mut manifest = read(&path);
    // A previous tool can still own the file after the profile fell back to its live defaults.
    let previous = json!({"tool_id":"previous","tool_config_digest":"v1:previous","fx_px":600.0});
    manifest["grasp_setup"]["servo_gain"] = json!(0.357);
    manifest["grasp_setup"]["fx_px"] = json!(733.5);
    fs::write(&path, manifest.to_string()).unwrap();
    fs::write(&setup, previous.to_string()).unwrap();
    restore(&mut r, &dir).await;
    let cfg = r.sup.published_config().await.unwrap();
    let g = cfg.config.grasp.as_ref().unwrap();
    assert_eq!((g.servo_gain, g.fx_px), (0.357, 733.5));
    let saved = read(r.deps.setup_path.as_ref().unwrap());
    assert_eq!(saved["fx_px"], json!(733.5));
    assert_eq!(saved["servo_gain"], json!(0.357));
    // A partial manifest cannot borrow one half of a conflicting stamp.
    manifest
        .as_object_mut()
        .unwrap()
        .remove("tool_config_digest");
    fs::write(&path, manifest.to_string()).unwrap();
    reject(&mut r, RESTORE, body.clone(), "INVALID_COMMAND").await;
    for key in ["tool_id", "files", "joint_zero_offsets"] {
        manifest.as_object_mut().unwrap().remove(key);
    }
    fs::write(&path, manifest.to_string()).unwrap();
    for raw in [
        "[]",
        "{",
        r#"{"tool_id":4}"#,
        r#"{"tool_config_digest":true}"#,
        r#"{"tool_id":"a","tool_id":"b"}"#,
    ] {
        fs::write(&setup, raw).unwrap();
        reject(&mut r, RESTORE, body.clone(), "INVALID_COMMAND").await;
    }
    fs::write(&setup, previous.to_string()).unwrap();
    restore(&mut r, &dir).await;
    manifest["tool_id"] = Value::Null;
    manifest["tool_config_digest"] = Value::Null;
    fs::write(&path, manifest.to_string()).unwrap();
    fs::write(
        &setup,
        r#"{"tool_id":null,"tool_config_digest":null,"table_z_m":0.02}"#,
    )
    .unwrap();
    restore(&mut r, &dir).await;
    fs::remove_file(&setup).unwrap();
    restore(&mut r, &dir).await;
}

#[tokio::test]
async fn declared_zero_companions_must_be_readable_and_valid_before_restore() {
    let mut r = rig().await;
    let dir = r.deps.backup_dir.join("legacy");
    fs::create_dir_all(&dir).unwrap();
    for name in ["poses.json", "gripper_calib.json"] {
        fs::write(
            dir.join("manifest.json"),
            json!({"reason":"software_zero","files":["manifest.json",name]}).to_string(),
        )
        .unwrap();
        reject(
            &mut r,
            armd::motor_zero::RESTORE_PATH,
            request(&dir),
            "PERSIST_FAILED",
        )
        .await;
        fs::write(dir.join(name), "[]").unwrap();
        reject(
            &mut r,
            armd::motor_zero::RESTORE_PATH,
            request(&dir),
            "PERSIST_FAILED",
        )
        .await;
        fs::write(dir.join(name), "{}").unwrap();
        let reply = cmd(&mut r, armd::motor_zero::RESTORE_PATH, request(&dir)).await;
        assert_eq!(reply["offsets_after"], json!(vec![0.0; 7]), "{reply}");
    }
}

#[tokio::test]
async fn camera_restore_checks_both_mounts_before_put_and_normalises_published_quaternions() {
    let mut r = rig().await;
    apply(&mut r).await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let original = read(&path);
    for pointer in ["/camera_mount", "/calibration/camera_mount"] {
        for (key, bad) in [
            ("body_size_m", json!([-0.01, 0.04, 0.04])),
            ("body_size_m", json!([0.04, 0.201, 0.04])),
            ("body_size_m", json!([0.04, 0.04, 1e100])),
            ("offset_m", json!([-0.301, 0.0, 0.0])),
            ("offset_m", json!([0.0, 1e100, 0.0])),
            ("rot_deg", json!(1e100)),
            ("tilt_deg", json!(-1e100)),
            ("q_end_cam", json!([0.0, 0.0, 0.0, 0.0])),
        ] {
            let mut broken = original.clone();
            broken.pointer_mut(pointer).unwrap()[key] = bad;
            fs::write(&path, broken.to_string()).unwrap();
            reject(&mut r, RESTORE, request(&dir), "INVALID_COMMAND").await;
        }
    }

    let mut repaired = original;
    for pointer in ["/camera_mount", "/calibration/camera_mount"] {
        let mount = repaired.pointer_mut(pointer).unwrap();
        mount["body_size_m"] = json!([0.2, 0.04, 0.04]);
        for v in mount["q_end_cam"].as_array_mut().unwrap() {
            *v = json!(v.as_f64().unwrap() * 1.0005);
        }
    }
    fs::write(&path, repaired.to_string()).unwrap();
    restore(&mut r, &dir).await;
    let cfg = r.sup.published_config().await.unwrap();
    let stored: CalibrationFile = serde_json::from_slice(&fs::read(&r.deps.path).unwrap()).unwrap();
    for m in [
        &cfg.config.camera_mount,
        &cfg.calibration.as_ref().unwrap().camera_mount,
        &stored.camera_mount,
    ] {
        assert_eq!(m.body_size_m, Some([0.2, 0.04, 0.04]));
        let norm = m
            .q_end_cam
            .unwrap()
            .iter()
            .map(|x| x * x)
            .sum::<f64>()
            .sqrt();
        assert!((norm - 1.0).abs() < 1e-12, "{norm}");
    }
}

#[tokio::test]
async fn camera_records_validate_supplied_intrinsics_and_mount_pairs_on_both_paths() {
    let mut r = rig().await;
    apply(&mut r).await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let disk = dir.join("calibration.json");
    let original = read(&path);
    let good = read(&disk);
    for (field, value) in [
        ("/camera_mount/offset_m", Value::Null),
        ("/camera_mount/q_end_cam", Value::Null),
        ("/intrinsics/fx", json!("bad")),
        ("/intrinsics/fy", json!(99.0)),
        ("/intrinsics/cx", json!(640.0)),
        ("/intrinsics/cy", json!(0.0)),
        ("/intrinsics/k2", json!(-11.0)),
        ("/intrinsics/p1", json!(1.1)),
        ("/intrinsics/width", json!(641)),
        ("/intrinsics/height", json!(361)),
        ("/intrinsics/marker_size", json!(-0.001)),
    ] {
        let mut broken = good.clone();
        *broken.pointer_mut(field).unwrap() = value;
        let mut manifest = original.clone();
        manifest["calibration"] = broken.clone();
        fs::write(&path, manifest.to_string()).unwrap();
        reject(&mut r, RESTORE, request(&dir), "INVALID_COMMAND").await;
        fs::write(&path, original.to_string()).unwrap();
        fs::write(&disk, broken.to_string()).unwrap();
        reject(&mut r, RESTORE, request(&dir), "INVALID_COMMAND").await;
        fs::write(&disk, good.to_string()).unwrap();
        fs::write(&r.deps.path, broken.to_string()).unwrap();
        reject(&mut r, APPLY, apply_body(false), "PERSIST_FAILED").await;
        fs::write(&r.deps.path, good.to_string()).unwrap();
    }
    let mut legacy = original;
    legacy["calibration"]["intrinsics"] = json!({"fx":830.0});
    fs::write(&path, legacy.to_string()).unwrap();
    fs::write(&disk, legacy["calibration"].to_string()).unwrap();
    restore(&mut r, &dir).await;
    assert_eq!(read(&r.deps.path)["intrinsics"], json!({"fx":830.0}));
}

#[tokio::test]
async fn camera_restore_validates_final_tilt_and_preserves_legacy_setup_write_semantics() {
    let mut r = rig().await;
    apply(&mut r).await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let mut manifest = read(&path);
    let setup = r.deps.setup_path.clone().unwrap();
    for present in [true, false] {
        if !present {
            manifest.as_object_mut().unwrap().remove("grasp_setup");
        }
        let before = r.sup.published_config().await.unwrap();
        let revision = before.grasp_setup_revision;
        let bytes = fs::read(&setup).unwrap();
        manifest["camera_mount"]["tilt_deg"] = json!(61.0);
        fs::write(&path, manifest.to_string()).unwrap();
        reject(&mut r, RESTORE, request(&dir), "INVALID_COMMAND").await;
        let tilt = if present { 17.25 } else { -23.5 };
        manifest["camera_mount"]["tilt_deg"] = json!(tilt);
        fs::write(&path, manifest.to_string()).unwrap();
        restore(&mut r, &dir).await;
        let cfg = r.sup.published_config().await.unwrap();
        assert_eq!(cfg.config.camera_mount.tilt_deg, tilt as f32);
        assert_eq!(cfg.config.grasp.as_ref().unwrap().camera_tilt_deg, tilt);
        assert_eq!(cfg.grasp_setup_revision, revision + u64::from(present));
        if present {
            assert_eq!(read(&setup)["camera_tilt_deg"], json!(tilt));
        } else {
            assert_eq!(fs::read(&setup).unwrap(), bytes);
            let mut expected = before.config.grasp.clone().unwrap();
            expected.camera_tilt_deg = tilt;
            assert_eq!(json!(cfg.config.grasp), json!(expected));
        }
    }
}

#[tokio::test]
async fn camera_restore_rejects_conflicting_transforms_before_cross_tool_refresh() {
    let mut r = rig().await;
    apply(&mut r).await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let mut original = read(&path);
    original["tool_id"] = json!("previous");
    original["tool_config_digest"] = json!("v1:previous");
    for (key, value) in [
        ("offset_m", json!([0.01, -0.02, 0.03])),
        ("q_end_cam", json!(q_tilt(-30.0))),
    ] {
        let mut conflict = original.clone();
        conflict["camera_mount"][key] = value;
        fs::write(&path, conflict.to_string()).unwrap();
        reject(&mut r, RESTORE, request(&dir), "INVALID_COMMAND").await;
    }
    for v in original["camera_mount"]["q_end_cam"]
        .as_array_mut()
        .unwrap()
    {
        *v = json!(-1.0005 * v.as_f64().unwrap());
    }
    fs::write(&path, original.to_string()).unwrap();
    restore(&mut r, &dir).await;
    let cfg = r.sup.published_config().await.unwrap();
    let stored = &cfg.calibration.as_ref().unwrap().camera_mount;
    assert_eq!(cfg.config.camera_mount.q_end_cam, stored.q_end_cam);
    assert_eq!(cfg.config.camera_mount.offset_m, stored.offset_m);
    let restarted = ArmSupervisor::new(ArmConfig::rebot_dm());
    calibration::load_into(&restarted, &r.deps.path, None)
        .await
        .unwrap();
    let inner = restarted.inner().read().await;
    assert!(inner.calibration_load_error.is_none());
    assert_eq!(inner.config.camera_mount.offset_m, stored.offset_m);
    for (a, b) in inner
        .config
        .camera_mount
        .q_end_cam
        .unwrap()
        .into_iter()
        .zip(stored.q_end_cam.unwrap())
    {
        assert!((a - b).abs() < 1e-12);
    }
}

#[tokio::test]
async fn camera_restore_validates_after_removing_historical_zero_and_omits_empty_files() {
    let mut r = rig().await;
    let dir = apply(&mut r).await;
    let path = dir.join("manifest.json");
    let mut manifest = read(&path);
    let zero = JointZero::new(&OFFSETS, "software", "rest");
    manifest
        .as_object_mut()
        .unwrap()
        .remove("joint_zero_offsets");
    manifest["calibration"] = json!({"joint_zero":zero, "table_z_m":0.02});
    fs::write(&path, manifest.to_string()).unwrap();
    reject(&mut r, RESTORE, request(&dir), "INVALID_COMMAND").await;
    for record in [json!({"joint_zero": zero}), json!({})] {
        manifest["calibration"] = record;
        fs::write(&path, manifest.to_string()).unwrap();
        assert!(r.deps.path.is_file());
        restore(&mut r, &dir).await;
        assert!(!r.deps.path.exists());
        let cfg = r.sup.published_config().await.unwrap();
        assert!(cfg.calibration.is_none());
        assert_eq!(cfg.joint_zero_offsets, vec![0.0; 7]);
        let restarted = ArmSupervisor::new(ArmConfig::rebot_dm());
        calibration::load_into(&restarted, &r.deps.path, None)
            .await
            .unwrap();
        let inner = restarted.inner().read().await;
        assert!(inner.calibration.is_none() && inner.calibration_load_error.is_none());
        drop(inner);
        apply(&mut r).await;
    }
}
