//! The manifest publishes a backup. Only a failed build before that point can be removed.
use std::{
    fs, io,
    path::{Path, PathBuf},
};

use super::{ArmdState, CalibError, CalibrationFile};
use crate::joint_zero::JointZero;
use crate::model::CameraMount;
use crate::persist::{self, PublishOutcome};
use serde::de::{Deserialize, Deserializer, Error, MapAccess, SeqAccess, Visitor};
use serde_json::{json, Map, Value};

/// Keep original bytes for copying and typed decoding. Deserializing directly to a struct
/// would also accept positional arrays, and a plain JSON map silently drops duplicate keys.
pub(crate) fn parse_object(text: &str) -> serde_json::Result<Value> {
    struct Unique(Value);
    struct Json;
    impl<'de> Deserialize<'de> for Unique {
        fn deserialize<D: Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
            de.deserialize_any(Json).map(Self)
        }
    }
    impl<'de> Visitor<'de> for Json {
        type Value = Value;
        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("JSON without duplicate keys")
        }
        fn visit_bool<E>(self, v: bool) -> Result<Value, E> {
            Ok(v.into())
        }
        fn visit_str<E>(self, v: &str) -> Result<Value, E> {
            Ok(v.into())
        }
        fn visit_i64<E>(self, v: i64) -> Result<Value, E> {
            Ok(v.into())
        }
        fn visit_u64<E>(self, v: u64) -> Result<Value, E> {
            Ok(v.into())
        }
        fn visit_f64<E>(self, v: f64) -> Result<Value, E> {
            Ok(v.into())
        }
        fn visit_unit<E>(self) -> Result<Value, E> {
            Ok(Value::Null)
        }
        fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Value, A::Error> {
            let mut values = Vec::new();
            while let Some(Unique(value)) = seq.next_element()? {
                values.push(value);
            }
            Ok(Value::Array(values))
        }
        fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Value, A::Error> {
            let mut fields = Map::new();
            while let Some((key, Unique(value))) = map.next_entry::<String, Unique>()? {
                if fields.insert(key, value).is_some() {
                    return Err(A::Error::custom("duplicate object key"));
                }
            }
            Ok(Value::Object(fields))
        }
    }
    let mut de = serde_json::Deserializer::from_str(text);
    let object = de.deserialize_map(Json)?;
    de.end()?;
    Ok(object)
}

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

const CALIB: &str = "calibration.json";
const SETUP: &str = "grasp_setup.json";
const VISION: &str = "vision_intrinsics.json";
const MANIFEST: &str = "manifest.json";
const KNOWN: &[&str] = &[CALIB, SETUP, VISION, "poses.json", "gripper_calib.json"];
type Copies<'a> = Vec<(&'a str, String)>;

fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.into())
}

/// Paths always come from KNOWN, never from the manifest. Legacy archives may omit files.
fn read_copies(dir: &Path, manifest: &Value, camera: bool) -> io::Result<Copies<'static>> {
    let declared = match manifest.get("files") {
        None => &[][..],
        Some(Value::Array(items)) if items.iter().all(Value::is_string) => items.as_slice(),
        _ => return Err(invalid("manifest files must be a string array")),
    };
    let mut files = Vec::new();
    for &name in KNOWN {
        let required = declared.iter().any(|v| v == name) || (camera && name == VISION);
        if !required && name != CALIB && !(camera && name == SETUP) {
            continue;
        }
        match read_if_file(&dir.join(name))? {
            Some(text) => files.push((name, text)),
            None if required => {
                return Err(io::Error::new(
                    io::ErrorKind::NotFound,
                    format!("missing {name}"),
                ))
            }
            None => {}
        }
    }
    Ok(files)
}

#[derive(Default)]
struct Companions {
    setup: Option<Value>,
    vision: Option<Map<String, Value>>,
}

fn validate_companions(files: &Copies<'_>) -> Result<Companions, String> {
    let mut checked = Companions::default();
    for (name, text) in files {
        if *name == CALIB {
            continue;
        }
        let object = parse_object(text).map_err(|e| format!("{name}: {e}"))?;
        if *name == VISION {
            checked.vision =
                Some(super::validate_intrinsics(&object).map_err(|e| format!("{name}: {e}"))?);
        }
        if *name == SETUP {
            tool_stamp(&object)?;
            checked.setup = Some(object);
        }
    }
    Ok(checked)
}

pub(crate) fn read_zero_calibration(dir: &Path, manifest: &Value) -> io::Result<Option<String>> {
    let copies = read_copies(dir, manifest, false)?;
    validate_companions(&copies).map_err(invalid)?;
    Ok(copies
        .into_iter()
        .find(|(name, _)| *name == CALIB)
        .map(|(_, raw)| raw))
}

fn optional_object(v: &Value, key: &str) -> Result<(), String> {
    if v.get(key)
        .is_some_and(|field| !field.is_null() && !field.is_object())
    {
        return Err(format!("{key} must be an object"));
    }
    Ok(())
}

fn calibration_shape(value: &Value) -> Result<(), String> {
    for name in [
        "camera_mount",
        "joint_zero",
        "kinematics",
        "tool",
        "acceptance",
        "stale",
        "intrinsics",
    ] {
        optional_object(value, name)?;
    }
    if value["joint_zero"]["joints"]
        .as_array()
        .is_some_and(|a| a.iter().any(|v| !v.is_object()))
    {
        return Err("joint_zero.joints entries must be objects".into());
    }
    Ok(())
}

/// Check the decoded f32 values before any vision PUT. A legacy profile mount
/// can omit its offset, whereas a calibrated mount must also pass CalibrationFile::validate.
fn check_mount(mount: &mut CameraMount) -> Result<(), String> {
    mount.validate_body_size()?;
    if !mount.rot_deg.is_finite() || !mount.tilt_deg.is_finite() {
        return Err("camera_mount angles must be finite".into());
    }
    if mount
        .offset_m
        .is_some_and(|v| v.iter().any(|x| !x.is_finite() || x.abs() > 0.3))
    {
        return Err("camera_mount.offset_m must be finite and within 0.3 m".into());
    }
    mount.normalise_q()
}

/// Both disk copies and embedded calibration records must describe a complete
/// calibrated mount, or no camera at all (including an empty legacy object).
fn check_record(file: &mut CalibrationFile) -> Result<(), String> {
    check_mount(&mut file.camera_mount)?;
    if let Some(intrinsics) = &file.intrinsics {
        super::intrinsics::validate_record(intrinsics)?;
    }
    if file != &CalibrationFile::default() {
        file.validate()?;
    }
    Ok(())
}

/// Startup takes the calibrated transform from the persisted record. Keep
/// profile fields and independent tilt, but never publish a different transform.
fn reconcile_mount(live: &mut CameraMount, stored: &CameraMount) -> Result<(), String> {
    let Some(q) = stored.q_end_cam else {
        return Ok(());
    };
    let top = live
        .q_end_cam
        .ok_or("missing calibrated camera_mount.q_end_cam")?;
    // Both were normalized by check_mount. q and -q encode the same rotation.
    let same = [1.0, -1.0].into_iter().any(|sign| {
        top.iter()
            .zip(q)
            .all(|(a, b)| (a - sign * b).abs() <= 16.0 * f64::EPSILON)
    });
    if !same || live.offset_m != stored.offset_m {
        return Err("camera_mount and calibration disagree on the calibrated transform".into());
    }
    live.q_end_cam = Some(q);
    live.offset_m = stored.offset_m;
    Ok(())
}

/// A camera restore does not restore the historical zero or motor qualification.
/// Validate what will actually be written with the same rules used on startup.
pub(super) fn merge_live_records(
    target: &mut ArmdState,
    current: Option<&CalibrationFile>,
) -> Result<(), CalibError> {
    let mut file = target.calibration.take().unwrap_or_default();
    file.joint_zero = current.and_then(|c| c.joint_zero.clone());
    file.mit_qualification = current.and_then(|c| c.mit_qualification.clone());
    if file != CalibrationFile::default() {
        file.validate().map_err(CalibError::invalid)?;
        target.calibration = Some(file);
    }
    Ok(())
}

/// Derive the setup the RT owner will expose. A missing setup only updates
/// the existing in-memory tilt, without a setup write or revision change.
pub(super) fn published_setup(
    after: &ArmdState,
    current: Option<&super::GraspSetup>,
) -> Result<Option<super::GraspSetup>, CalibError> {
    let mut published = after.grasp_setup.as_ref().or(current).cloned();
    if let Some(g) = &mut published {
        g.camera_tilt_deg = f64::from(after.camera_mount.tilt_deg);
        g.validate()
            .map_err(|e| CalibError::invalid(format!("grasp setup: {e}")))?;
    }
    Ok(published)
}

/// Compare at the driver's f32 precision. An absent zero record means every offset is zero.
/// When creating an archive the manifest comes from the live driver. On restore the profile
/// supplies the expected dimension independently, including for archives without a zero record.
pub(crate) fn checked_zero(
    manifest: &Value,
    text: Option<&str>,
    dof: Option<usize>,
) -> Result<Option<crate::joint_zero::JointZero>, String> {
    let target = text
        .map(|raw| {
            let value = parse_object(raw).map_err(|e| e.to_string())?;
            calibration_shape(&value)?;
            let mut file =
                serde_json::from_str::<CalibrationFile>(raw).map_err(|e| e.to_string())?;
            check_record(&mut file)?;
            Ok::<_, String>(file)
        })
        .transpose()
        .map_err(|e| format!("calibration.json: {e}"))?
        .and_then(|file| file.joint_zero);
    check_offsets(manifest, target.as_ref(), dof)?;
    Ok(target)
}

fn check_offsets(
    manifest: &Value,
    target: Option<&JointZero>,
    dof: Option<usize>,
) -> Result<(), String> {
    if let Some(zero) = target {
        zero.validate(dof)?;
    }
    let Some(declared) = manifest.get("joint_zero_offsets") else {
        return Ok(()); // Older manifests carried only the reason.
    };
    let offsets = declared
        .as_array()
        .filter(|v| !v.is_empty() && dof.is_none_or(|n| v.len() == n))
        .ok_or("invalid joint_zero_offsets dimension")?;
    let actual = target.map_or_else(|| vec![0.0; offsets.len()], JointZero::offsets);
    if offsets.len() != actual.len()
        || !offsets.iter().zip(actual).all(|(raw, value)| {
            raw.as_f64()
                .is_some_and(|x| x.is_finite() && x as f32 == value && (value != 0.0 || x == 0.0))
        })
    {
        return Err("joint_zero_offsets do not match calibration.json".into());
    }
    Ok(())
}

fn tool_stamp(value: &Value) -> Result<(Option<&str>, Option<&str>), String> {
    let field = |name: &str| match value.get(name) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.as_str())),
        Some(_) => Err(format!("{name} must be a string")),
    };
    Ok((field("tool_id")?, field("tool_config_digest")?))
}

fn resolve_tool(target: &mut ArmdState, setup: Option<&Value>) -> Result<(), String> {
    let Some(raw) = setup else {
        return Ok(());
    };
    let disk = tool_stamp(raw)?;
    let live = (
        target.tool_id.as_deref(),
        target.tool_config_digest.as_deref(),
    );
    // A tool switch can leave the previous tool's file on disk while the running
    // setup falls back to profile defaults. Never combine the two identities.
    match live {
        (Some(_), Some(_)) => {}
        (None, None) => {
            target.tool_id = disk.0.map(str::to_owned);
            target.tool_config_digest = disk.1.map(str::to_owned);
        }
        _ if disk != (None, None) && disk != live => {
            return Err("partial manifest tool conflicts with grasp_setup.json".into())
        }
        _ => {}
    }
    Ok(())
}

fn calibration_text<'a>(copies: &'a Copies<'_>) -> Option<&'a str> {
    copies
        .iter()
        .find(|(name, _)| *name == CALIB)
        .map(|(_, text)| text.as_str())
}

fn check_camera(
    raw: &str,
    manifest: &Value,
    copies: &Copies<'_>,
    dof: Option<usize>,
) -> Result<(ArmdState, Map<String, Value>), String> {
    for key in ["camera_mount", "calibration", "grasp_setup"] {
        optional_object(manifest, key)?;
    }
    calibration_shape(&manifest["calibration"])?;
    tool_stamp(manifest)?;
    let mut target: ArmdState =
        serde_json::from_str(raw).map_err(|e| format!("{MANIFEST}: {e}"))?;
    check_mount(&mut target.camera_mount)?;
    if let Some(c) = &mut target.calibration {
        check_record(c)?;
        reconcile_mount(&mut target.camera_mount, &c.camera_mount)?;
    }
    if let Some(g) = &target.grasp_setup {
        g.validate().map_err(|e| format!("grasp setup: {e}"))?;
    }
    let checked = validate_companions(copies)?;
    resolve_tool(&mut target, checked.setup.as_ref())?;
    let vision = checked.vision.ok_or("missing vision_intrinsics.json")?;
    let record = target
        .calibration
        .as_ref()
        .and_then(|c| c.joint_zero.as_ref());
    check_offsets(manifest, record, dof)?;
    let text = calibration_text(copies);
    let disk = checked_zero(manifest, text, dof)?;
    // Older camera manifests have no offset vector. Compare their two records
    // only if a disk copy was present. A retire staging target has no copies.
    if text.is_some() && manifest.get("joint_zero_offsets").is_none() {
        let nonzero = |z: Option<&JointZero>| z.filter(|v| !v.is_zero()).map(JointZero::offsets);
        if nonzero(record) != nonzero(disk.as_ref()) {
            return Err("manifest and calibration.json joint zero disagree".into());
        }
    }
    Ok((target, vision))
}

fn read_error(name: &str, e: io::Error) -> CalibError {
    let detail = format!("backup {name}: {e}");
    if e.kind() == io::ErrorKind::NotFound {
        CalibError::new(404, "BACKUP_NOT_FOUND", detail)
    } else {
        CalibError::invalid(detail)
    }
}

pub(crate) fn read_manifest(dir: &Path, name: &str) -> Result<(String, Value), CalibError> {
    let raw = read_if_file(&dir.join(MANIFEST))
        .map_err(|e| read_error(name, e))?
        .ok_or_else(|| {
            CalibError::new(
                404,
                "BACKUP_NOT_FOUND",
                format!("backup {name}: missing {MANIFEST}"),
            )
        })?;
    let manifest = parse_object(&raw)
        .map_err(|e| CalibError::invalid(format!("backup {name}: {MANIFEST}: {e}")))?;
    Ok((raw, manifest))
}

pub(super) fn read_camera(
    dir: &Path,
    name: &str,
    dof: usize,
) -> Result<(ArmdState, Map<String, Value>), CalibError> {
    let (raw, manifest) = read_manifest(dir, name)?;
    let copies = read_copies(dir, &manifest, true).map_err(|e| read_error(name, e))?;
    check_camera(&raw, &manifest, &copies, Some(dof))
        .map_err(|e| CalibError::invalid(format!("backup {name}: {e}")))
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
        let text = path.map(read_if_file).transpose()?.flatten();
        if let Some(text) = text {
            files.push(name);
            contents.push((name, text));
        }
    }
    manifest["files"] = json!(files);
    let text = serde_json::to_string_pretty(&manifest)?;
    if vision.is_some() {
        check_camera(&text, &manifest, &contents, None).map_err(invalid)?;
    } else {
        validate_companions(&contents).map_err(invalid)?;
        checked_zero(&manifest, calibration_text(&contents), None).map_err(invalid)?;
    }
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
    fn archive_preserves_legacy_objects_and_rejects_damaged_inputs_before_publication() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("backups");
        let calib = tmp.path().join("calibration.json");
        let setup = tmp.path().join("grasp_setup.json");
        let poses = tmp.path().join("poses.json");
        let gripper = tmp.path().join("gripper_calib.json");
        let companions = [
            ("grasp_setup.json", Some(setup.as_path())),
            ("poses.json", Some(poses.as_path())),
            ("gripper_calib.json", Some(gripper.as_path())),
        ];
        let save = || archive(&root, &calib, json!({"reason":"test"}), None, &companions);
        let legacy = "  { \"legacy\": [ 1, true, null ] }\n";
        for path in [&calib, &setup, &poses, &gripper] {
            for bad in ["{", "[]", "null", "4", "{} {}", r#"{"k":0,"k":1}"#] {
                fs::write(path, bad).unwrap();
                assert_eq!(save().unwrap_err().kind(), io::ErrorKind::InvalidData);
                assert_eq!(fs::read_to_string(path).unwrap(), bad);
                assert!(!root.exists());
            }
            fs::write(path, legacy).unwrap();
        }
        let dir = save().unwrap();
        for path in [&calib, &setup, &poses, &gripper] {
            assert_eq!(
                fs::read_to_string(dir.join(path.file_name().unwrap())).unwrap(),
                legacy
            );
        }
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
