//! Exercise restore over the production WS path with the mock executor and local files.
use super::*;
use armd::{joint_zero::JointZero, motor_zero::RESTORE_PATH};
use std::fs;

async fn assert_rejected(r: &mut Rig, count: usize, before: &[u8], offsets: &[f32]) {
    let reply = cmd(r, RESTORE_PATH, json!({"backup":"saved"})).await;
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert_eq!(reply["code"], "INVALID_COMMAND", "{reply}");
    assert_eq!(backups(r), count);
    assert_eq!(fs::read(&r.deps.path).unwrap(), before);
    let cfg = r.sup.published_config().await.unwrap();
    assert_eq!(cfg.joint_zero_offsets, offsets);
    assert!(!cfg.calibration_busy);
}

#[tokio::test]
async fn zero_backup_rejects_disagreement_before_writes_and_restores_legacy_files() {
    let mut r = rig().await;
    let dir = r.deps.backup_dir.join("saved");
    fs::create_dir_all(&dir).unwrap();
    let manifest = dir.join("manifest.json");
    let copy = dir.join("calibration.json");
    let body = json!({"backup":"saved"});
    let offsets = [0.0_f32, 0.125, 0.0, 0.0, 0.0, 0.0, 0.0];
    let file = json!({"joint_zero":JointZero::new(&offsets, "software", "rest")});
    let original = json!({"reason":"software_zero", "joint_zero_offsets":offsets});
    fs::write(&manifest, original.to_string()).unwrap();
    fs::write(&copy, file.to_string()).unwrap();
    let ack = cmd(&mut r, RESTORE_PATH, body.clone()).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert_eq!(ack["offsets_after"], json!(offsets));
    let before = fs::read(&r.deps.path).unwrap();
    let count = backups(&r);
    let mut other = offsets;
    other[1] = -0.125;
    for (declared, contents) in [
        (json!(offsets), Some(json!({}))),
        (json!(offsets), None),
        (
            json!(offsets),
            Some(json!({"joint_zero":JointZero::new(&other, "software", "rest")})),
        ),
        (json!(vec![0.0; 6]), None),
        (Value::Null, Some(file.clone())),
        (json!(["0", 0, 0, 0, 0, 0, 0]), Some(file.clone())),
    ] {
        fs::write(
            &manifest,
            json!({"reason":"software_zero", "joint_zero_offsets":declared}).to_string(),
        )
        .unwrap();
        if let Some(value) = contents {
            fs::write(&copy, value.to_string()).unwrap();
        } else if copy.exists() {
            fs::remove_file(&copy).unwrap();
        }
        assert_rejected(&mut r, count, &before, &offsets).await;
    }

    // Older manifests have no offsets to compare. A positional array must not decode
    // as the default struct, and coercing the typed file through Value would hide duplicates.
    fs::write(&manifest, json!({"reason":"software_zero"}).to_string()).unwrap();
    let duplicate = file.to_string().replace(
        r#""method":"software""#,
        r#""method":"motor","method":"software""#,
    );
    for bad in [
        "[]",
        "{",
        "false",
        r#"{"joint_zero":null,"joint_zero":null}"#,
        &duplicate,
    ] {
        fs::write(&copy, bad).unwrap();
        assert_rejected(&mut r, count, &before, &offsets).await;
    }
    fs::write(&manifest, r#"{"reason":"other","reason":"software_zero"}"#).unwrap();
    fs::write(&copy, "{}").unwrap();
    assert_rejected(&mut r, count, &before, &offsets).await;

    // A missing live calibration can no longer produce a restorable backup of non-zero offsets.
    fs::write(&manifest, json!({"reason":"software_zero"}).to_string()).unwrap();
    fs::remove_file(&copy).unwrap();
    fs::remove_file(&r.deps.path).unwrap();
    let reply = cmd(&mut r, RESTORE_PATH, body.clone()).await;
    assert_eq!(reply["code"], "PERSIST_FAILED", "{reply}");
    assert_eq!(backups(&r), count);
    assert!(!r.deps.path.exists());
    assert_eq!(
        r.sup.published_config().await.unwrap().joint_zero_offsets,
        offsets
    );

    fs::write(&r.deps.path, before).unwrap();
    let reply = cmd(&mut r, RESTORE_PATH, body.clone()).await;
    assert_eq!(reply["offsets_after"], json!(vec![0.0; 7]), "{reply}");
    assert_eq!(
        r.sup.published_config().await.unwrap().joint_zero_offsets,
        [0.0; 7]
    );
    fs::write(&copy, file.to_string()).unwrap();
    let reply = cmd(&mut r, RESTORE_PATH, body.clone()).await;
    assert_eq!(reply["offsets_after"], json!(offsets), "{reply}");
    fs::write(
        &manifest,
        json!({"reason":"software_zero","joint_zero_offsets":vec![0.0;7]}).to_string(),
    )
    .unwrap();
    fs::remove_file(&copy).unwrap();
    let reply = cmd(&mut r, RESTORE_PATH, body).await;
    assert_eq!(reply["offsets_after"], json!(vec![0.0; 7]), "{reply}");
    assert_eq!(
        r.sup.published_config().await.unwrap().joint_zero_offsets,
        [0.0; 7]
    );
}

#[tokio::test]
async fn zero_backup_refuses_damaged_pose_or_gripper_copy_until_repaired() {
    let dir = tempfile::tempdir().unwrap();
    let poses = dir.path().join("poses.json");
    let gripper = dir.path().join("gripper_calib.json");
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    {
        let mut inner = sup.inner().write().await;
        inner.poses.path = Some(poses.clone());
        inner.gripper_calib_path = Some(gripper.clone());
    }
    let mut r = rig_sup(sup, |d| {
        (d.join("calibration.json"), d.join("grasp_setup.json"))
    })
    .await;
    let source = r.deps.backup_dir.join("saved");
    fs::create_dir_all(&source).unwrap();
    fs::write(
        source.join("manifest.json"),
        r#"{"reason":"software_zero"}"#,
    )
    .unwrap();
    let offsets = [0.0_f32, 0.125, 0.0, 0.0, 0.0, 0.0, 0.0];
    fs::write(
        source.join("calibration.json"),
        json!({"joint_zero":JointZero::new(&offsets, "software", "rest")}).to_string(),
    )
    .unwrap();
    let body = json!({"backup":"saved"});
    let repaired = "  {}\n";
    for path in [&poses, &gripper] {
        for bad in ["{", "[]"] {
            fs::write(path, bad).unwrap();
            let reply = cmd(&mut r, RESTORE_PATH, body.clone()).await;
            assert_eq!(reply["code"], "PERSIST_FAILED", "{reply}");
            assert_eq!(fs::read_to_string(path).unwrap(), bad);
            assert_eq!(backups(&r), 1);
            assert!(!r.deps.path.exists());
            let cfg = r.sup.published_config().await.unwrap();
            assert_eq!(cfg.joint_zero_offsets, [0.0; 7]);
            assert!(!cfg.calibration_busy);
        }
        fs::write(path, repaired).unwrap();
    }
    let reply = cmd(&mut r, RESTORE_PATH, body).await;
    assert_eq!(reply["offsets_after"], json!(offsets), "{reply}");
    let backup = Path::new(reply["backup"].as_str().unwrap());
    for name in ["poses.json", "gripper_calib.json"] {
        assert_eq!(fs::read_to_string(backup.join(name)).unwrap(), repaired);
    }
}
