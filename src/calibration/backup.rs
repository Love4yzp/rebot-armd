//! The manifest publishes a backup. Only a failed build before that point can be removed.
use std::{
    fs, io,
    path::{Path, PathBuf},
};

use crate::persist::{self, PublishOutcome};
use serde_json::{json, Value};

fn read_if_file(path: &Path) -> io::Result<Option<String>> {
    match fs::metadata(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            // A broken symlink is a configured input that cannot be backed up.
            match fs::symlink_metadata(path) {
                Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
                Err(e) => return Err(e),
                Ok(_) => return Err(e),
            }
        }
        Err(e) => return Err(e),
        Ok(m) if !m.is_file() => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{} is not a regular file", path.display()),
            ))
        }
        Ok(_) => {}
    }
    fs::read_to_string(path).map(Some)
}

/// Older zero archives can omit a calibration file when none existed.
pub(crate) fn read_zero_calibration(dir: &Path, manifest: &Value) -> io::Result<Option<String>> {
    let files = match manifest.get("files") {
        None => &[][..],
        Some(Value::Array(a)) if a.iter().all(Value::is_string) => a.as_slice(),
        Some(_) => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "manifest files must be a string array",
            ))
        }
    };
    let text = read_if_file(&dir.join("calibration.json"))?;
    if text.is_none() && files.iter().any(|v| v == "calibration.json") {
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            "missing calibration.json",
        ));
    }
    Ok(text)
}

pub(super) fn build_dir(
    dir: &Path,
    build: impl FnOnce() -> io::Result<PublishOutcome>,
) -> io::Result<()> {
    fs::create_dir(dir)?;
    match build() {
        Ok(PublishOutcome::Published) => Ok(()),
        Ok(PublishOutcome::PublishedDurabilityUnconfirmed(w)) => Err(io::Error::other(format!(
            "backup {} published but dir fsync failed: {w}",
            dir.display()
        ))),
        Err(error) => match fs::remove_dir_all(dir) {
            Ok(()) => Err(error),
            Err(cleanup) => Err(io::Error::new(
                error.kind(),
                format!(
                    "{error}; could not clean up incomplete backup {}: {cleanup}",
                    dir.display()
                ),
            )),
        },
    }
}

pub(crate) fn archive(
    root: &Path,
    calib: &Path,
    mut manifest: Value,
    vision: Option<&Value>,
    companions: &[(&str, Option<&Path>)],
) -> io::Result<PathBuf> {
    let mut contents = Vec::new();
    if let Some(v) = vision {
        contents.push(("vision_intrinsics.json", serde_json::to_string_pretty(v)?));
    }
    let mut files: Vec<_> = contents.iter().map(|(name, _)| *name).collect();
    files.push("manifest.json");
    for (name, path) in
        std::iter::once(("calibration.json", Some(calib))).chain(companions.iter().copied())
    {
        if let Some(text) = path.map(read_if_file).transpose()?.flatten() {
            files.push(name);
            contents.push((name, text));
        }
    }
    manifest["files"] = json!(files);
    let text = serde_json::to_string_pretty(&manifest)?;
    persist::create_dir_all_durable_under(root, calib.parent().filter(|p| p.is_dir()))?;
    let dir = root.join(super::backup_name(root));
    build_dir(&dir, || {
        for (name, body) in contents {
            persist::write_atomic(&dir.join(name), &body)?;
        }
        persist::write_atomic_outcome(&dir.join("manifest.json"), &text).map_err(io::Error::other)
    })?;
    if let PublishOutcome::PublishedDurabilityUnconfirmed(w) =
        persist::PendingDirSync::for_path(&dir).sync_parent_dir()
    {
        return Err(io::Error::other(format!(
            "backup {} published but root fsync failed: {w}",
            dir.display()
        )));
    }
    Ok(dir)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn failed_write_removes_only_a_directory_created_by_this_call() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("backup");
        let manifest = dir.join("manifest.json");
        fs::create_dir(&dir).unwrap();
        fs::write(&manifest, "original").unwrap();
        assert_eq!(
            build_dir(&dir, || panic!()).unwrap_err().kind(),
            io::ErrorKind::AlreadyExists
        );
        assert_eq!(fs::read_to_string(manifest).unwrap(), "original");

        let new = tmp.path().join("new");
        let err = build_dir(&new, || {
            persist::write_atomic(&new.join("calibration.json"), "copy")?;
            fs::create_dir(new.join("manifest.json"))?;
            persist::write_atomic_outcome(&new.join("manifest.json"), "{}")
                .map_err(io::Error::other)
        })
        .unwrap_err();
        assert!(err.to_string().contains("rename"), "{err}");
        assert!(!new.exists());
        assert_eq!(fs::read_dir(tmp.path()).unwrap().count(), 1);
    }

    #[test]
    fn published_manifest_survives_a_directory_sync_failure() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("backup");
        let manifest = dir.join("manifest.json");
        let err = build_dir(&dir, || {
            persist::StagedWrite::stage(manifest.clone(), "{}".into())
                .and_then(|w| {
                    w.publish_with_dir_sync(|_| Err(io::Error::other("injected sync error")))
                })
                .map_err(io::Error::other)
        })
        .unwrap_err();
        assert!(err.to_string().contains("injected sync error"));
        assert_eq!(fs::read_to_string(manifest).unwrap(), "{}");
    }

    #[test]
    fn missing_declared_calibration_is_not_a_zero_offset_restore() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let manifest = json!({"files": ["manifest.json", "calibration.json"]});
        assert!(read_zero_calibration(dir, &json!({})).unwrap().is_none());
        assert_eq!(
            read_zero_calibration(dir, &manifest).unwrap_err().kind(),
            io::ErrorKind::NotFound
        );
        fs::create_dir(dir.join("calibration.json")).unwrap();
        assert_eq!(
            read_zero_calibration(dir, &manifest).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
    }

    #[test]
    fn malformed_zero_archive_file_list_is_rejected_even_with_a_copy() {
        let tmp = tempfile::tempdir().unwrap();
        let read = |files: Value| read_zero_calibration(tmp.path(), &json!({"files":files}));
        assert!(read(json!([])).unwrap().is_none());
        for files in [json!(null), json!("calibration.json"), json!([1])] {
            assert_eq!(read(files).unwrap_err().kind(), io::ErrorKind::InvalidData);
        }
        fs::write(tmp.path().join("calibration.json"), "{}").unwrap();
        assert_eq!(
            read(json!(["calibration.json", false])).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
        assert_eq!(
            read(json!(["calibration.json"])).unwrap().as_deref(),
            Some("{}")
        );
    }

    #[test]
    fn zero_backup_rejects_damaged_companions_before_creation_and_can_retry() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("backups");
        let calib = tmp.path().join("calibration.json");
        let poses = tmp.path().join("poses.json");
        let save = || {
            archive(
                &root,
                &calib,
                json!({"reason":"software_zero"}),
                None,
                &[("poses.json", Some(&poses))],
            )
        };
        assert!(read_if_file(tmp.path()).is_err());
        fs::write(&poses, [0xff]).unwrap();
        assert_eq!(save().unwrap_err().kind(), io::ErrorKind::InvalidData);
        assert!(!root.exists());
        fs::write(&poses, "{}").unwrap();
        let dir = save().unwrap();
        let manifest: Value =
            serde_json::from_slice(&fs::read(dir.join("manifest.json")).unwrap()).unwrap();
        assert_eq!(manifest["files"], json!(["manifest.json", "poses.json"]));
        assert_eq!(fs::read(dir.join("poses.json")).unwrap(), b"{}");
    }
}
