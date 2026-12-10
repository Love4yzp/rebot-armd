use super::conf::{self, Bits};
use super::*;

fn bits(m: bool, f: bool, r: u16) -> Bits { Bits { mirror: m, flip: f, rotation: r } }

// ---- parser parity with camera_conf.c (app_ipcam_CameraConf_Load) ----

#[test]
fn parser_matches_the_vi_loader_vectors() {
    let cases: &[(&str, Bits)] = &[
        ("", bits(false, false, 0)),
        ("CAM_MIRROR=1\nCAM_FLIP=1\nCAM_ROTATION=180\n", bits(true, true, 180)),
        // comments, blank lines, whitespace around key and value, CRLF, tabs
        ("# CAM_MIRROR=1\n\n  CAM_FLIP = 1 \r\n\tCAM_ROTATION\t=\t180\t\n", bits(false, true, 180)),
        // strtol: sign and leading zeros accepted, trailing garbage refused
        ("CAM_MIRROR=+1\nCAM_FLIP=01\nCAM_ROTATION=0180\n", bits(true, true, 180)),
        ("CAM_MIRROR=-0\nCAM_FLIP=1x\nCAM_ROTATION=180.0\n", bits(false, false, 0)),
        ("CAM_MIRROR=0x1\nCAM_FLIP=true\nCAM_ROTATION=\n", bits(false, false, 0)),
        // out of range values keep the previous value; the last valid line wins
        ("CAM_ROTATION=180\nCAM_ROTATION=90\nCAM_MIRROR=1\nCAM_MIRROR=2\n", bits(true, false, 180)),
        ("CAM_ROTATION=180\nCAM_ROTATION=0\n", bits(false, false, 0)),
        ("CAM_ROTATION=270\nCAM_ROTATION=-180\nCAM_ROTATION=99999999999999999999999\n", bits(false, false, 0)),
        // keys are case-sensitive and exact; quotes are not stripped (the supervisor's parser does)
        ("cam_mirror=1\nCAM_MIRRORX=1\nCAM_FLIP=\"1\"\n", bits(false, false, 0)),
        // not KEY=VALUE, a second '=' belongs to the value
        ("CAM_MIRROR\nCAM_FLIP==1\nCAM_ROTATION=180=\n", bits(false, false, 0)),
        // no trailing newline
        ("CAM_FLIP=1", bits(false, true, 0)),
        // a NUL ends the C string
        ("CAM_MIRROR=1\0garbage\nCAM_FLIP=1\n", bits(true, true, 0)),
    ];
    for (text, want) in cases {
        assert_eq!(conf::parse(text.as_bytes()), *want, "{text:?}");
    }
}

#[test]
fn parser_splits_long_lines_like_fgets_128() {
    // 127 bytes per fgets chunk: the tail of a long comment line is parsed as a line of its own
    let mut line = "#".repeat(127);
    line.push_str("CAM_ROTATION=180\n");
    assert_eq!(conf::parse(line.as_bytes()).rotation, 180);
    // a key line longer than one chunk is cut: its value never ends
    let long = format!("CAM_FLIP={}1\n", " ".repeat(130));
    assert!(!conf::parse(long.as_bytes()).flip);
}

#[test]
fn effective_orientation_of_bits() {
    assert_eq!(bits(false, false, 0).effective(), Orientation::Deg0);
    assert_eq!(bits(true, true, 0).effective(), Orientation::Deg180);
    assert_eq!(bits(false, false, 180).effective(), Orientation::Deg180);
    assert_eq!(bits(true, true, 180).effective(), Orientation::Deg0);
    assert_eq!(bits(true, false, 0).effective(), Orientation::Mirrored);
    assert_eq!(bits(false, true, 180).effective(), Orientation::Mirrored);
    assert_eq!(bits(false, true, 0).effective(), Orientation::Flipped);
    assert_eq!(bits(true, false, 180).effective(), Orientation::Flipped);
    assert_eq!(serde_json::to_value(Orientation::Deg180).unwrap(), "deg180");
    assert_eq!(serde_json::to_value(FailCode::VisionRestartTimeout).unwrap(), "VISION_RESTART_TIMEOUT");
}

// ---- canonical writer ----

#[test]
fn render_is_canonical_and_keeps_other_lines() {
    let existing = b"# set by the console\nCAM_MIRROR=1\nFOO=bar\nCAM_FLIP=1\nCAM_FLIP=0\n# end";
    let out = conf::render(Some(existing), Bits::canonical(180));
    assert_eq!(
        String::from_utf8(out.clone()).unwrap(),
        "# set by the console\nFOO=bar\n# end\nCAM_MIRROR=0\nCAM_FLIP=0\nCAM_ROTATION=180\n"
    );
    assert_eq!(conf::parse(&out), Bits::canonical(180));
    let fresh = conf::render(None, Bits::canonical(0));
    assert_eq!(conf::parse(&fresh), Bits::canonical(0));
    // a long comment hiding a key in its second fgets chunk is replaced, so the result parses canonically
    let tricky = format!("{}CAM_MIRROR=1\nX=1\n", "#".repeat(127));
    let out = conf::render(Some(tricky.as_bytes()), Bits::canonical(0));
    assert_eq!(conf::parse(&out), Bits::canonical(0));
    let out = String::from_utf8(out).unwrap();
    assert!(out.contains("X=1\n"));
    // the long unknown line is kept whole (the canonical lines after it win)
    assert!(out.starts_with(&format!("{}CAM_MIRROR=1\n", "#".repeat(127))), "{out}");
}

#[test]
fn set_rotation_writes_atomically_and_failure_leaves_the_file_unchanged() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("camera.conf");
    std::fs::write(&path, "CAM_MIRROR=1\nCAM_FLIP=1\nKEEP=me\n").unwrap();
    conf::set_rotation(&path, 180).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(conf::parse(text.as_bytes()), Bits::canonical(180));
    assert!(text.contains("KEEP=me"));
    assert!(conf::set_rotation(&path, 90).is_err());
    assert_eq!(std::fs::read_to_string(&path).unwrap(), text);
    // the rename fails (the target is a non-empty directory): nothing changes, no temporary file stays
    let blocked = dir.path().join("blocked");
    std::fs::create_dir(&blocked).unwrap();
    std::fs::write(blocked.join("x"), "1").unwrap();
    assert!(conf::write_atomic(&blocked, b"CAM_ROTATION=180\n").is_err());
    assert!(blocked.is_dir());
    let names: Vec<String> = std::fs::read_dir(dir.path()).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
    assert!(names.iter().all(|n| !n.contains(".tmp.")), "{names:?}");
    // a directory that does not exist: an error, no file
    let missing = dir.path().join("nope").join("camera.conf");
    assert!(conf::set_rotation(&missing, 180).is_err());
    assert!(!missing.exists());
}

#[test]
fn cli_sets_and_reads_the_rotation() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("camera.conf").to_string_lossy().into_owned();
    let args = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    assert_eq!(conf::cli_main(&args(&["set-rotation", "180", "--path", &path])), 0);
    assert_eq!(conf::load(std::path::Path::new(&path)).unwrap().0, Bits::canonical(180));
    assert_eq!(conf::cli_main(&args(&["set-rotation", "90", "--path", &path])), 2);
    assert_eq!(conf::cli_main(&args(&["get", "--path", &path])), 0);
    assert_eq!(conf::cli_main(&args(&["bogus"])), 2);
}

#[test]
fn capture_rotation_of_intrinsics() {
    assert_eq!(capture_rotation(None), 0);
    assert_eq!(capture_rotation(Some(&serde_json::json!({"fx": 1.0}))), 0);
    assert_eq!(capture_rotation(Some(&serde_json::json!({"capture_rotation_deg": 180}))), 180);
    assert_eq!(capture_rotation(Some(&serde_json::json!({"capture_rotation_deg": 90}))), 0);
}

#[test]
fn a_failed_directory_sync_after_the_rename_is_not_reported_as_unchanged() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("camera.conf");
    std::fs::write(&path, "CAM_ROTATION=0\n").unwrap();
    let r = conf::write_atomic_with(&path, b"CAM_ROTATION=180\n", |_| Err(std::io::Error::other("EIO")));
    assert!(matches!(r, Err(conf::WriteError::DurabilityUnknown(_))), "{r:?}");
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "CAM_ROTATION=180\n", "renamed into place");
}

fn apply_body(capture: serde_json::Value) -> serde_json::Map<String, serde_json::Value> {
    serde_json::json!({ "capture": capture }).as_object().unwrap().clone()
}

#[test]
fn calibration_capture_without_a_recorded_instance_is_stale() {
    let g = |i: &str| serde_json::json!({"instance_id": i, "frame_seq": 3});
    let refused = |c: serde_json::Value| match capture_rotation_of_samples(&apply_body(c), &view().unwrap()) {
        Err(crate::supervisor::ArmError::Detailed { code, .. }) => code,
        other => panic!("{other:?}"),
    };
    // no service (feature off): `capture` is not validated (fix7 4)
    assert_eq!(capture_rotation_of_samples(&apply_body(serde_json::json!({"rotation_deg": 180, "generations": [g("a")]})), &view().unwrap()).unwrap(), 0);
    // with the service: wrong or incomplete capture is stale
    set_gate_for_test(0);
    assert_eq!(refused(serde_json::json!({"rotation_deg": 180, "generations": [g("a")]})), "CALIBRATION_CAPTURE_STALE");
    assert_eq!(refused(serde_json::json!({"rotation_deg": 0, "generations": []})), "CALIBRATION_CAPTURE_STALE");
    assert_eq!(refused(serde_json::json!({"rotation_deg": 0, "generations": [{"frame_seq": 1}]})), "CALIBRATION_CAPTURE_STALE");
    // an older client without `capture`: accepted only without the service (fix6 2)
    disable_gate();
    assert_eq!(capture_rotation_of_samples(&serde_json::Map::new(), &view().unwrap()).unwrap(), 0);
    set_gate_for_test(0);
    assert!(capture_rotation_of_samples(&serde_json::Map::new(), &view().unwrap()).is_err());
    set_gate_for_test(180);
    assert!(capture_rotation_of_samples(&serde_json::Map::new(), &view().unwrap()).is_err());
    disable_gate();
}

#[test]
fn rollback_and_restore_keep_the_intrinsics_stamp() {
    let mut v = serde_json::json!({"fx": 820.0, "fy": 818.0, "cx": 331.0, "cy": 170.5, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
        "width": 640, "height": 360, "capture_rotation_deg": 180});
    assert_eq!(crate::calibration::validate_intrinsics(&v).unwrap()["capture_rotation_deg"], 180);
    v["capture_rotation_deg"] = serde_json::json!(0);
    assert_eq!(crate::calibration::validate_intrinsics(&v).unwrap()["capture_rotation_deg"], 0, "0 is a stamp too (G1)");
    v.as_object_mut().unwrap().remove("capture_rotation_deg");
    assert!(crate::calibration::validate_intrinsics(&v).unwrap().get("capture_rotation_deg").is_none(), "unstamped stays unstamped");
    assert_eq!(stamp_capture(serde_json::Map::new(), 0)["capture_rotation_deg"], 0);
    v["capture_rotation_deg"] = serde_json::json!(90);
    assert!(crate::calibration::validate_intrinsics(&v).is_err());
}
