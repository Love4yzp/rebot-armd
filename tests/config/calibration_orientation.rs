//! Calibration and the camera image orientation: the record, retire, provenance, feature-off parity.

use super::*;

// ---- CO-D4: one orientation record, written by the calibration transaction ----

fn apply_at(rot: u16) -> Value {
    let mut b = apply_body(false);
    b["capture"] = json!({"orientation": rot, "generations": [{"instance_id": "sim", "frame_seq": 1}]});
    b
}

fn record(r: &Rig) -> Value {
    let t = std::fs::read_to_string(&r.deps.path).unwrap();
    serde_json::from_str::<Value>(&t).unwrap()["orientation"].clone()
}

async fn measure_code(r: &Rig) -> (u16, Value) {
    let resp = reqwest::Client::new().post(format!("http://{}/api/v1/grasp/measure", r.addr)).json(&json!({"label": "cup"})).send().await.unwrap();
    (resp.status().as_u16(), resp.json().await.unwrap_or(Value::Null))
}

#[tokio::test]
async fn a_recalibration_clears_the_mismatch_end_to_end() {
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(record(&r), json!(0), "the transaction wrote the record");
    // the image is turned elsewhere: geometry refuses, naming both orientations
    armd::camera_orientation::set_gate_for_test(180);
    let (s, v) = measure_code(&r).await;
    assert_eq!((s, v["code"].as_str(), v["calibration_rotation"].clone(), v["image_rotation"].clone()),
        (409, Some("CALIBRATION_ORIENTATION_MISMATCH"), json!(0), json!(180)), "{v}");
    // recalibration in the turned image is allowed and clears it
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(180)).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(record(&r), json!(180));
    assert_eq!(r.mock.lock().unwrap().values["capture_rotation_deg"], json!(180), "rebot-vision's copy in the same transaction");
    let (s, v) = measure_code(&r).await;
    assert_ne!(v["code"].as_str(), Some("CALIBRATION_ORIENTATION_MISMATCH"), "{s} {v}");
    // an image box binds with the generation of its frame, never untagged (fix5 C)
    assert!(armd::camera_orientation::bind_request(&json!({"box_norm": [0.4, 0.4, 0.6, 0.6], "generation": {"instance_id": "sim", "frame_seq": 3}})).is_ok());
    assert!(armd::camera_orientation::bind_request(&json!({"box_norm": [0.4, 0.4, 0.6, 0.6]})).is_err());
    // samples of another orientation are refused
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str()), (Some("command_reject"), Some("CALIBRATION_CAPTURE_STALE")), "{reply}");
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn retire_requires_explicit_confirmation_before_staging_or_mutation() {
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    let calib = std::fs::read(&r.deps.path).unwrap();
    let setup = std::fs::read(r.deps.setup_path.as_ref().unwrap()).unwrap();
    let live = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    let vision = mock_fx(&r);
    let archived = calibration::list_backups(&r.deps);
    let entries = backups(&r);
    assert_eq!(entries, 1);
    for body in [json!({}), json!({"confirm": false}), json!({"confirm": "true"}), json!({"confirm": 1}), json!({"confirm": null})] {
        let reply = cmd(&mut r, "/api/v1/calibration/retire", body).await;
        assert_eq!((reply["type"].as_str(), reply["status"].as_u64(), reply["code"].as_str()),
            (Some("command_reject"), Some(400), Some("INVALID_COMMAND")), "{reply}");
        assert_eq!(backups(&r), entries);
        assert_eq!(calibration::list_backups(&r.deps), archived);
        assert_eq!(std::fs::read(&r.deps.path).unwrap(), calib);
        assert_eq!(std::fs::read(r.deps.setup_path.as_ref().unwrap()).unwrap(), setup);
        assert_eq!(mock_fx(&r), vision);
        let current = r.sup.published_config().await.unwrap();
        assert!(current.camera_calibrated());
        assert_eq!(json!(current.grasp_setup().unwrap()), json!(live));
    }
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn retire_backup_failure_preserves_the_live_calibration_and_releases_the_transaction() {
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    let calib = std::fs::read(&r.deps.path).unwrap();
    let path = r.deps.setup_path.clone().unwrap();
    let setup = std::fs::read(&path).unwrap();
    let vision = mock_fx(&r);
    let archived = calibration::list_backups(&r.deps);
    let root = r.deps.backup_dir.clone();
    let paths = || std::fs::read_dir(&root).unwrap()
        .map(|e| e.unwrap().file_name()).collect::<std::collections::BTreeSet<_>>();
    let entries = paths();
    // Each failed archive must leave both the original bytes and the in-memory setup intact.
    let live = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    let calibration_path = r.deps.path.clone();
    for (source, original) in [(&path, &setup), (&calibration_path, &calib)] {
        for bad in [&[0xff][..], b"{", b"[]"] {
            std::fs::write(source, bad).unwrap();
            let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
            assert_eq!((reply["type"].as_str(), reply["code"].as_str(), reply["step"].as_str()),
                (Some("command_reject"), Some("PERSIST_FAILED"), Some("backup")), "{reply}");
            assert_eq!(std::fs::read(source).unwrap(), bad);
            let (other, expected) = if source == &path { (&calibration_path, &calib) } else { (&path, &setup) };
            assert_eq!(&std::fs::read(other).unwrap(), expected);
            assert_eq!(mock_fx(&r), vision);
            let current = r.sup.published_config().await.unwrap();
            assert!(current.camera_calibrated());
            assert_eq!(json!(current.grasp_setup().unwrap()), json!(live));
            assert_eq!(calibration::list_backups(&r.deps), archived);
            assert!(staging_dirs(&r).is_empty());
            assert_eq!(paths(), entries);
        }
        std::fs::write(source, original).unwrap();
    }
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert!(reply["backup_id"].is_string());
    assert!(!r.sup.published_config().await.unwrap().camera_calibrated());
    let restored = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": reply["backup_id"]})).await;
    assert_eq!(restored["type"], "command_ack", "{restored}");
    assert!(r.sup.published_config().await.unwrap().camera_calibrated());
    assert_eq!(record(&r), json!(0));
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn retiring_archives_the_calibration_and_its_backup_restores_with_the_record() {
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    let backup_id = reply["backup_id"].as_str().expect("backup_id").to_string();
    // no camera calibration remains (the file held nothing else, so it is gone)
    let file: Value = std::fs::read_to_string(&r.deps.path).ok().map_or(Value::Null, |t| serde_json::from_str(&t).unwrap());
    assert!(file["camera_mount"]["q_end_cam"].is_null() && file["orientation"].is_null() && file["intrinsics"].is_null(), "{file}");
    let v: Value = reqwest::get(format!("http://{}/api/v1/calibration", r.addr)).await.unwrap().json().await.unwrap();
    assert!(v["camera_mount"]["q_end_cam"].is_null(), "{v}");
    // the image may now turn without a mismatch; restoring the archive brings its record back
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": backup_id})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(record(&r), json!(0));
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn retiring_resets_only_the_camera_calibration_and_keeps_the_kinematic_correction() {
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", with_kin(apply_at(0), kin_value())).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_model(&r, Some(kin_correction())).await;
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    // calibration.json stays with the correction; the camera part and what is bound to it are gone
    let file: CalibrationFile = serde_json::from_str(&std::fs::read_to_string(&r.deps.path).unwrap()).unwrap();
    assert_eq!(file.kinematics.as_ref().map(|k| k.joints), Some(kin_correction()), "kinematics kept");
    assert!(file.camera_mount.q_end_cam.is_none() && file.intrinsics.is_none() && file.orientation.is_none() && file.table_z_m.is_none(), "{file:?}");
    assert_model(&r, Some(kin_correction())).await;
    assert!(!r.sup.published_config().await.unwrap().camera_calibrated());
    // rebot-vision: principal point at the centre, no distortion, focal lengths kept
    {
        let m = r.mock.lock().unwrap();
        let g = |k: &str| m.values[k].as_f64().unwrap();
        assert_eq!((g("cx"), g("cy"), g("k1"), g("k2"), g("p1"), g("p2"), g("k3")), (320.0, 180.0, 0.0, 0.0, 0.0, 0.0, 0.0));
        assert_eq!((g("fx"), g("fy")), (831.5, 829.0));
    }
    // grasp setup: principal point and grip point reset, fx/fy kept
    // grasp setup: every calibration-derived field is the profile's again (fix6 4), on disk and live
    let prof = armd::ArmConfig::rebot_dm().grasp.unwrap_or_default();
    let gs: Value = serde_json::from_str(&std::fs::read_to_string(r.deps.setup_path.as_ref().unwrap()).unwrap()).unwrap();
    let live = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    for g in [serde_json::to_value(&live).unwrap(), gs.clone()] {
        assert_eq!((g["cx_px"].clone(), g["cy_px"].clone(), g["grip_pixel_norm"].clone()), (json!(prof.cx_px), json!(prof.cy_px), json!(prof.grip_pixel_norm)), "{g}");
        assert_eq!((g["fx_px"].as_f64(), g["fy_px"].as_f64(), g["table_z_m"].as_f64()), (Some(prof.fx_px), Some(prof.fy_px), Some(prof.table_z_m)), "{g}");
    }
    assert_ne!(prof.fx_px, 831.5, "the test needs a profile focal length other than the solved one");
    // the archive restores the calibrated values
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": reply["backup_id"]})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert!(reply.get("dropped_task_overrides").is_none(), "fix11 3: a same-tool restore strips nothing: {reply}");
    let live = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    assert_eq!((live.fx_px, live.fy_px, live.table_z_m), (831.5, 829.0, 0.012));
    armd::camera_orientation::disable_gate();
}

#[test]
fn retire_camera_fields_keeps_every_non_camera_record() {
    let mut f = calib_file(q_tilt(-15.0));
    f.orientation = Some(180);
    assert_eq!(calibration::retire_camera_fields(f.clone()), None, "a camera calibration only: nothing left");
    f.kinematics = Some(serde_json::from_value(kin_value()).unwrap());
    f.mit_qualification = Some(json!({"joints": []}));
    let kept = calibration::retire_camera_fields(f.clone()).expect("non-camera records left");
    assert_eq!((kept.kinematics, kept.mit_qualification), (f.kinematics, f.mit_qualification));
    assert!(kept.camera_mount.q_end_cam.is_none() && kept.camera_mount.offset_m.is_none() && kept.orientation.is_none());
}

fn staging_dirs(r: &Rig) -> Vec<String> {
    std::fs::read_dir(&r.deps.backup_dir).map(|d| d.flatten().map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with("retire-")).collect()).unwrap_or_default()
}

#[tokio::test]
async fn a_retire_leaves_no_staging_and_the_backup_list_names_only_real_backups() {
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    // the restore transaction fails at the vision write: nothing changes, the staging is gone
    { let mut m = r.mock.lock().unwrap(); m.fail_put = Some(m.puts + 1); }
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert!(staging_dirs(&r).is_empty(), "{:?}", staging_dirs(&r));
    // success (a fresh rig: the failed vision write leaves the first one reconciling): the archive
    // is listed, the staged target is neither on disk nor in the list
    drop(r);
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert!(staging_dirs(&r).is_empty(), "{:?}", staging_dirs(&r));
    let v: Value = reqwest::get(format!("http://{}/api/v1/calibration", r.addr)).await.unwrap().json().await.unwrap();
    let names: Vec<&str> = v["backups"].as_array().unwrap().iter().filter_map(|b| b["name"].as_str()).collect();
    assert!(names.contains(&reply["backup_id"].as_str().unwrap()), "{names:?} {reply}");
    assert!(names.iter().all(|n| !n.starts_with("retire-")), "{names:?}");
    // a leftover staging directory (crash) is never listed
    std::fs::create_dir_all(r.deps.backup_dir.join("retire-20260101T000000000Z")).unwrap();
    std::fs::write(r.deps.backup_dir.join("retire-20260101T000000000Z/manifest.json"), "{}").unwrap();
    let v: Value = reqwest::get(format!("http://{}/api/v1/calibration", r.addr)).await.unwrap().json().await.unwrap();
    assert!(v["backups"].as_array().unwrap().iter().all(|b| !b["name"].as_str().unwrap().starts_with("retire-")), "{v}");
    // never restorable (fix6 8), and removed at the next start
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": "retire-20260101T000000000Z"})).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str()), (Some("command_reject"), Some("BACKUP_NOT_FOUND")), "{reply}");
    std::env::set_var("ARMD_CALIBRATION_BACKUPS", &r.deps.backup_dir); // own process (nextest)
    let _ = CalibrationDeps::from_env(None, armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap());
    assert!(staging_dirs(&r).is_empty(), "{:?}", staging_dirs(&r));
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn a_camera_frame_move_is_refused_when_the_camera_view_changes_during_planning() {
    use armd::api::ws::{set_test_ws_blocking_plan_paused, test_ws_blocking_plan_blocked_count, test_ws_connection_id_for_supervisor};
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let conn = test_ws_connection_id_for_supervisor(&r.sup).unwrap();
    set_test_ws_blocking_plan_paused(&conn, true);
    let id = send_cmd(&mut r, "/api/v1/action/move_relative", json!({"frame": "camera", "d": [0.0, 0.0, 0.005]})).await;
    for _ in 0..200 { if test_ws_blocking_plan_blocked_count(&conn) > 0 { break; } tokio::time::sleep(Duration::from_millis(5)).await; }
    assert_eq!(test_ws_blocking_plan_blocked_count(&conn), 1, "the planner is paused");
    // the camera calibration changes while the move is planned (fix5 A): the admitted view is stale
    armd::camera_orientation::calibration_changed();
    set_test_ws_blocking_plan_paused(&conn, false);
    let reply = reply_for(&mut r, id).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str()), (Some("command_reject"), Some("CAMERA_GENERATION_CHANGED")), "{reply}");
    // the camera changes after every off-RT check, between the broker submission and the RT
    // installation (fix7 7): the epoch the WS path carries refuses it in the owner
    armd::api::ws::set_test_ws_before_action_submit(Some(Arc::new(armd::camera_orientation::calibration_changed)));
    let reply = cmd(&mut r, "/api/v1/action/move_relative", json!({"frame": "camera", "d": [0.0, 0.0, 0.005]})).await;
    armd::api::ws::set_test_ws_before_action_submit(None);
    assert_eq!((reply["type"].as_str(), reply["code"].as_str()), (Some("command_reject"), Some("CAMERA_GENERATION_CHANGED")), "{reply}");
    // unchanged view: the same move is admitted
    let reply = cmd(&mut r, "/api/v1/action/move_relative", json!({"frame": "camera", "d": [0.0, 0.0, 0.005]})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn an_apply_whose_camera_cannot_place_the_grip_point_resets_it() {
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    let cap = json!({"orientation": 0, "generations": [{"instance_id": "sim", "frame_seq": 1}]});
    let reply = cmd(&mut r, "/api/v1/calibration/apply", { let mut b = apply_body(false); b["capture"] = cap.clone(); b }).await;
    let placed = reply["grasp"]["grip_pixel_norm"].clone();
    assert_ne!(placed, json!([0.5, 0.5]), "the -15° mount places the grip point: {reply}");
    // v8 (-38°): the point under the jaws is outside the image; the old calibration's point is not kept (fix5 G)
    let reply = cmd(&mut r, "/api/v1/calibration/apply", { let mut b = apply_body_q(false, v8_q()); b["capture"] = cap; b }).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(reply["grasp"]["grip_pixel_norm"], json!([0.5, 0.5]), "{reply}");
}

#[tokio::test]
async fn retire_is_unknown_without_the_camera_orientation_feature() {
    let mut r = rig().await;
    armd::camera_orientation::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!((reply["type"].as_str(), reply["status"].as_u64(), reply["code"].as_str()), (Some("command_reject"), Some(404), Some("UNSUPPORTED")), "{reply}");
    assert!(r.sup.published_config().await.unwrap().camera_calibrated(), "nothing retired");
    armd::camera_orientation::disable_gate();
}

#[test]
fn calibration_apply_retire_and_restore_run_on_a_1_mib_worker_stack() {
    let rt = tokio::runtime::Builder::new_multi_thread().worker_threads(2).thread_stack_size(1 << 20).enable_all().build().unwrap();
    rt.block_on(async {
        tokio::spawn(async {
            std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
            let mut r = rig().await;
            armd::camera_orientation::set_gate_for_test(0);
            assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
            let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
            assert_eq!(reply["type"], "command_ack", "{reply}");
            let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": reply["backup_id"]})).await;
            assert_eq!(reply["type"], "command_ack", "{reply}");
            armd::camera_orientation::disable_gate();
        }).await.unwrap();
    });
}

#[tokio::test]
async fn an_apply_without_the_orientation_service_records_an_unknown_orientation() {
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_body(false)).await["type"], "command_ack");
    // fix12 1 (was None, fix5 K): explicit unknown, so a first enable never migrates it as 0°
    assert_eq!(record(&r), json!(armd::camera_orientation::UNKNOWN_RECORD), "the image orientation is unknown without the service");
}

#[tokio::test]
async fn without_the_orientation_feature_apply_and_sessions_behave_as_before() {
    let mut r = rig().await;
    r.mock.lock().unwrap().strict_keys = true; // a vision provider that refuses unknown fields (rebot-sim)
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_body(false)).await;
    assert_eq!(reply["type"], "command_ack", "no capture_rotation_deg in the PUT: {reply}");
    assert!(reply.get("dropped_task_overrides").is_none(), "fix11 3: no key with the feature off");
    assert!(r.mock.lock().unwrap().values.get("capture_rotation_deg").is_none_or(|v| v == 0), "stamp not written");
    // calibration.json and the preview carry no stamp either; a `capture` is not validated (fix7 4)
    assert!(reply["calibration"]["intrinsics"].get("capture_rotation_deg").is_none(), "{reply}");
    let file: Value = serde_json::from_str(&std::fs::read_to_string(&r.deps.path).unwrap()).unwrap();
    // no vision stamp; the record is the explicit unknown one (fix12 1)
    assert!(file["intrinsics"].get("capture_rotation_deg").is_none() && file["orientation"] == json!(armd::camera_orientation::UNKNOWN_RECORD), "{file}");
    let mut preview = apply_body(true);
    preview["capture"] = json!({"orientation": 180, "generations": [{"instance_id": "x"}]});
    let p = cmd(&mut r, "/api/v1/calibration/apply", preview).await;
    assert_eq!(p["type"], "command_ack", "{p}");
    assert!(p["after"]["calibration"]["intrinsics"].get("capture_rotation_deg").is_none(), "{p}");
    let placed = reply["grasp"]["grip_pixel_norm"].clone();
    // an unplaceable grip point is kept (origin/main), not reset
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_body_q(false, v8_q())).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(reply["grasp"]["grip_pixel_norm"], placed, "{reply}");
    // a stored session gets no orientation record
    let dir = tempfile::tempdir().unwrap();
    let m = armd::calibration_sessions::store(dir.path(), json!({"kind": "camera", "views": [{"generation": {"instance_id": "a", "frame_seq": 1}}]})
        .as_object().unwrap().clone(), 10).unwrap();
    let body: Value = serde_json::from_str(&std::fs::read_to_string(dir.path().join(format!("{}.json", m["id"].as_str().unwrap()))).unwrap()).unwrap();
    assert!(body["orientation"].is_null(), "{body}");
}

/// rebot-vision's `/api/status` for the orientation service: instance `i<n>`, frames advancing.
struct StatusPort { instance: Arc<std::sync::atomic::AtomicU64>, seq: std::sync::atomic::AtomicU64, fail: Arc<std::sync::atomic::AtomicBool> }

impl armd::camera_orientation::VisionPort for StatusPort {
    fn status(&self) -> armd::camera_orientation::BoxFut<'_, Result<Value, String>> {
        if self.fail.load(std::sync::atomic::Ordering::SeqCst) { return Box::pin(async { Err("connection refused".to_string()) }); }
        let seq = self.seq.fetch_add(1, std::sync::atomic::Ordering::SeqCst) + 1;
        let v = json!({"instance_id": format!("i{}", self.instance.load(std::sync::atomic::Ordering::SeqCst)),
            "camera_orientation": {"effective": "deg0", "frame_seq": seq}});
        Box::pin(async move { Ok(v) })
    }
    fn restart(&self, _budget: Duration) -> armd::camera_orientation::BoxFut<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
}

#[tokio::test]
async fn a_vision_write_is_bound_to_the_rebot_vision_instance_it_read() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    let conf = r._dir.path().join("camera.conf");
    let instance = Arc::new(std::sync::atomic::AtomicU64::new(1));
    let svc = co::Service::new(co::Settings { conf_path: conf, poll: Duration::from_millis(5), ..co::Settings::default() },
        Arc::new(StatusPort { instance: instance.clone(), seq: 0.into(), fail: Arc::default() }));
    co::install(svc.clone());
    for _ in 0..20 { svc.monitor_once().await; if co::view().is_ok() { break; } }
    assert_eq!(co::view().unwrap().instance_id.as_deref(), Some("i1"));
    let cap = |i: &str| json!({"orientation": 0, "generations": [{"instance_id": i, "frame_seq": 3}]});
    // rebot-vision restarts while armd writes its intrinsics (fix6 3): ownership of the write is
    // unknown, nothing is committed and calibration stays inhibited (reconciling)
    let inst = instance.clone();
    r.mock.lock().unwrap().on_put = Some(Arc::new(move || { inst.fetch_add(1, std::sync::atomic::Ordering::SeqCst); }));
    let reply = cmd(&mut r, "/api/v1/calibration/apply", { let mut b = apply_body(false); b["capture"] = cap("i1"); b }).await;
    assert_eq!((reply["type"].as_str(), reply["step"].as_str(), reply["reconciling"].as_bool()), (Some("command_reject"), Some("vision"), Some(true)), "{reply}");
    assert!(reply["message"].as_str().unwrap_or("").contains("restarted during"), "{reply}");
    assert!(!r.sup.published_config().await.unwrap().camera_calibrated(), "nothing committed");
    co::disable_gate();
}


#[tokio::test]
async fn a_picked_grip_point_counts_as_camera_calibration_and_retire_resets_it() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    let svc = co::Service::new(co::Settings { conf_path: r._dir.path().join("camera.conf"), poll: Duration::from_millis(5), ..co::Settings::default() },
        Arc::new(StatusPort { instance: Arc::new(1.into()), seq: 0.into(), fail: Arc::default() }));
    co::install(svc.clone());
    for _ in 0..20 { svc.monitor_once().await; if co::view().is_ok() { break; } }
    let profile_grip = armd::ArmConfig::rebot_dm().grasp.unwrap_or_default().grip_pixel_norm;
    assert!(!r.sup.published_config().await.unwrap().camera_calibration_present());
    // the cockpit grip picker, no camera calibration (fix7 5)
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78], "generation": {"instance_id": "i1", "frame_seq": 1}})).await["type"], "command_ack");
    assert!(r.sup.published_config().await.unwrap().camera_calibration_present(), "a picked grip point is camera calibration");
    // turning the image would use it mirrored: the turn is refused until it is retired
    let e = svc.apply(&r.sup, 180).await.map(|_| ()).expect_err("refused");
    assert!(format!("{e:?}").contains("CALIBRATION_WOULD_BE_RETIRED"), "{e:?}");
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    let live = r.sup.published_config().await.unwrap();
    assert_eq!(live.grasp_setup().unwrap().grip_pixel_norm, profile_grip, "the grasp plan uses the profile's grip point again");
    assert!(!live.camera_calibration_present());
    co::disable_gate();
}

#[tokio::test]
async fn feature_on_vision_writes_need_a_producer_and_the_commit_its_camera_epoch() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    let fail = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let svc = co::Service::new(co::Settings { conf_path: r._dir.path().join("camera.conf"), poll: Duration::from_millis(5), ..co::Settings::default() },
        Arc::new(StatusPort { instance: Arc::new(1.into()), seq: 0.into(), fail: fail.clone() }));
    co::install(svc.clone());
    for _ in 0..20 { svc.monitor_once().await; if co::view().is_ok() { break; } }
    let body = || { let mut b = apply_body(false); b["capture"] = json!({"orientation": 0, "generations": [{"instance_id": "i1", "frame_seq": 3}]}); b };
    // rebot-vision's status does not answer: no producer identity, nothing written (fix7 3)
    fail.store(true, std::sync::atomic::Ordering::SeqCst);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", body()).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str()), (Some("command_reject"), Some("CAMERA_GENERATION_CHANGED")), "{reply}");
    assert_eq!(r.mock.lock().unwrap().revision, 0, "no intrinsics write");
    fail.store(false, std::sync::atomic::Ordering::SeqCst);
    // a retire (a restore underneath, no camera view) with the status failing: refused, nothing written
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", body()).await["type"], "command_ack");
    let puts = r.mock.lock().unwrap().revision;
    fail.store(true, std::sync::atomic::Ordering::SeqCst);
    let reply = cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str()), (Some("command_reject"), Some("CAMERA_GENERATION_CHANGED")), "{reply}");
    assert_eq!(r.mock.lock().unwrap().revision, puts, "no intrinsics write");
    fail.store(false, std::sync::atomic::Ordering::SeqCst);
    drop(r);
    // the camera epoch moves after the last off-RT check: the RT owner refuses the commit
    let mut r = rig().await;
    r.sup.set_config_commit_test_hooks(armd::rt_core::requests::config::ConfigCommitTestHooks {
        before_reserve: Some(Arc::new(co::calibration_changed)), ..Default::default() });
    let reply = cmd(&mut r, "/api/v1/calibration/apply", body()).await;
    assert_eq!(reply["type"], "command_reject", "{reply}");
    assert!(reply["message"].as_str().unwrap_or("").contains("camera changed"), "{reply}");
    assert!(!r.sup.published_config().await.unwrap().camera_calibrated(), "nothing committed");
    co::disable_gate();
}


#[tokio::test]
async fn an_image_space_setup_write_is_bound_to_its_view_and_records_the_orientation() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    co::set_gate_for_test(180); // the feature on, the image at 180°, no calibration
    let pick = |g: Value| json!({"grip_pixel_norm": [0.5, 0.78], "generation": g});
    // fix8 1: the picker names the frame it was picked in
    let rej = cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78]})).await;
    assert_eq!(rej["code"].as_str(), Some("CAMERA_GENERATION_REQUIRED"), "{rej}");
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", pick(json!({"instance_id": "x", "frame_seq": 1}))).await["type"], "command_ack");
    let cfg = r.sup.published_config().await.unwrap();
    assert_eq!(cfg.grasp_setup().unwrap().image_orientation, Some(180), "the record is stored with the pick");
    // at 180 the picked grip point is valid (no unknown-legacy loop); after an external turn to 0 it is refused
    co::check_setup(&co::view().unwrap(), cfg.calibration.as_ref(), cfg.config.grasp.as_ref()).unwrap();
    co::set_gate_for_test(0);
    let e = co::check_setup(&co::view().unwrap(), cfg.calibration.as_ref(), cfg.config.grasp.as_ref()).unwrap_err();
    assert!(format!("{e:?}").contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e:?}");
    // a client cannot set the record itself
    let rej = cmd(&mut r, "/api/v1/grasp/setup", json!({"image_orientation": 0})).await;
    assert_eq!(rej["type"], "command_reject", "{rej}");
    co::disable_gate();
}

#[tokio::test]
async fn an_image_space_task_override_counts_and_retire_clears_it() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    let svc = co::Service::new(co::Settings { conf_path: r._dir.path().join("camera.conf"), poll: Duration::from_millis(5), ..co::Settings::default() },
        Arc::new(StatusPort { instance: Arc::new(1.into()), seq: 0.into(), fail: Arc::default() }));
    co::install(svc.clone());
    for _ in 0..20 { svc.monitor_once().await; if co::view().is_ok() { break; } }
    let task = json!({"tasks": {"cup": {"overrides": {"grip_pixel_norm": [0.5, 0.7]}}}, "generation": {"instance_id": "i1", "frame_seq": 3}});
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", task).await["type"], "command_ack");
    assert!(r.sup.published_config().await.unwrap().camera_calibration_present(), "an image-space task override is camera calibration");
    let e = svc.apply(&r.sup, 180).await.map(|_| ()).expect_err("refused");
    assert!(format!("{e:?}").contains("CALIBRATION_WOULD_BE_RETIRED"), "{e:?}");
    assert_eq!(cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await["type"], "command_ack");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    assert!(!g.tasks["cup"].overrides.contains_key("grip_pixel_norm"), "retire cleared the override: {:?}", g.tasks["cup"]);
    assert!(!r.sup.published_config().await.unwrap().camera_calibration_present());
    co::disable_gate();
}

#[tokio::test]
async fn a_setup_with_an_orientation_record_loads_again_and_a_bad_key_keeps_the_rest() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    co::set_gate_for_test(180);
    let pick = json!({"grip_pixel_norm": [0.5, 0.78], "table_z_m": 0.031, "generation": {"instance_id": "x", "frame_seq": 1}});
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", pick).await["type"], "command_ack");
    co::disable_gate();
    // fix9 1: the file armd wrote loads on the next start with the same values
    let cfg = r.sup.published_config().await.unwrap();
    let profile = armd::ArmConfig::rebot_dm().grasp.unwrap_or_default();
    let path = r.deps.setup_path.clone().unwrap();
    let (s, out) = grasp::load_setup_for_tool(&path, &profile, &cfg.config.active_tool);
    assert_eq!(out, grasp::LoadOutcome::Loaded, "{out:?}");
    assert_eq!((s.image_orientation, s.grip_pixel_norm, s.table_z_m), (Some(180), [0.5, 0.78], 0.031));
    // one bad key: the other fields stay (not the profile's table height)
    let mut file: Value = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    file["no_such_field"] = json!(1);
    std::fs::write(&path, file.to_string()).unwrap();
    let (s, out) = grasp::load_setup_for_tool(&path, &profile, &cfg.config.active_tool);
    assert!(matches!(&out, grasp::LoadOutcome::Partial(e, d) if e.contains("no_such_field") && d == &vec!["no_such_field".to_string()]), "{out:?}");
    assert_eq!((s.table_z_m, s.grip_pixel_norm, s.image_orientation), (0.031, [0.5, 0.78], Some(180)));
    // the record is armd's: not in a task or a request override
    assert!(s.patched_request(&json!({"image_orientation": 0})).is_err());
    assert!(s.patched(&json!({"tasks": {"cup": {"overrides": {"image_orientation": 0}}}})).is_err());
}

#[tokio::test]
async fn a_tilt_only_setup_write_counts_as_camera_calibration() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    let svc = co::Service::new(co::Settings { conf_path: r._dir.path().join("camera.conf"), poll: Duration::from_millis(5), ..co::Settings::default() },
        Arc::new(StatusPort { instance: Arc::new(1.into()), seq: 0.into(), fail: Arc::default() }));
    co::install(svc.clone());
    for _ in 0..20 { svc.monitor_once().await; if co::view().is_ok() { break; } }
    assert!(!r.sup.published_config().await.unwrap().camera_calibration_present());
    let tilt = r.sup.published_config().await.unwrap().grasp_setup().unwrap().camera_tilt_deg + 7.0;
    let w = cmd(&mut r, "/api/v1/grasp/setup", json!({"camera_tilt_deg": tilt, "generation": {"instance_id": "i1", "frame_seq": 2}})).await;
    assert_eq!(w["type"], "command_ack", "{w}");
    // fix9 2: an off-profile tilt is camera calibration; the cockpit turn needs a retire
    assert!(r.sup.published_config().await.unwrap().camera_calibration_present());
    let e = svc.apply(&r.sup, 180).await.map(|_| ()).expect_err("refused");
    assert!(format!("{e:?}").contains("CALIBRATION_WOULD_BE_RETIRED"), "{e:?}");
    co::disable_gate();
}

/// Grasp planning (the dry run's first step) for `body`: Ok(effective setup) or the error text.
async fn plan(r: &Rig, body: Value) -> Result<grasp::GraspSetup, String> {
    let mut stamp = r.sup.capture_admission_stamp();
    stamp.connection_id = 1;
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&r.sup, stamp, std::time::Instant::now() + Duration::from_secs(10)).await.unwrap();
    grasp::prepare_from_snapshot(&snap, &body, stamp.estop_epoch).map(|p| p.request.setup.clone()).map_err(|e| format!("{e:?}"))
}

fn grasp_body(extra: Value) -> Value {
    let mut b = json!({"label": "cup", "box_norm": [0.4, 0.4, 0.6, 0.6], "generation": {"instance_id": "x", "frame_seq": 5}});
    for (k, v) in extra.as_object().unwrap() { b[k] = v.clone(); }
    b
}

#[tokio::test]
async fn grasp_planning_uses_a_pick_in_its_orientation_and_request_overrides_ride_on_the_box() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(180);
    // fix9 5: a request's own image-space override is bound by its box generation (no record needed)
    let s = plan(&r, grasp_body(json!({"overrides": {"grip_pixel_norm": [0.5, 0.7]}}))).await.expect("planned");
    assert_eq!(s.grip_pixel_norm, [0.5, 0.7]);
    // fix9 7: pick at 180 -> grasp planning not refused, aims at the pick
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78], "generation": {"instance_id": "x", "frame_seq": 1}})).await["type"], "command_ack");
    assert_eq!(plan(&r, grasp_body(json!({}))).await.expect("planned").grip_pixel_norm, [0.5, 0.78]);
    // an external turn to 0: planning refuses
    co::set_gate_for_test(0);
    let e = plan(&r, grasp_body(json!({}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    // a request override cannot set the record
    let e = plan(&r, grasp_body(json!({"overrides": {"image_orientation": 0}}))).await.unwrap_err();
    assert!(e.contains("image_orientation"), "{e}");
    co::disable_gate();
}

#[tokio::test]
async fn an_apply_drops_task_overrides_of_another_orientation_and_keeps_its_own() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let task = |grip: [f64; 2]| json!({"tasks": {"cup": {"overrides": {"grip_pixel_norm": grip}}}, "generation": {"instance_id": "x", "frame_seq": 1}});
    let cup = || grasp_body(json!({"task": "cup"}));
    // recorded 0 with the override; recalibrating at 0 keeps it (fix9 3)
    co::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", task([0.5, 0.7])).await["type"], "command_ack");
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    assert_eq!(plan(&r, cup()).await.expect("planned").grip_pixel_norm, [0.5, 0.7]);
    // the image is turned elsewhere and the camera recalibrated at 180: the 0° override goes in the
    // same transaction; the planned aim is the new calibration's grip point
    co::set_gate_for_test(180);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(180)).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert_eq!(reply["dropped_task_overrides"], json!(["cup.grip_pixel_norm"]), "fix10 5: the reply names what went");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    assert!(!g.tasks["cup"].overrides.contains_key("grip_pixel_norm"), "{:?}", g.tasks["cup"]);
    assert_eq!(plan(&r, cup()).await.expect("planned").grip_pixel_norm, g.grip_pixel_norm);
    co::disable_gate();
}

/// fix13 1: a task override kept by a feature-off cross-tool restore is not planned with under the
/// restored calibration's record.
#[tokio::test]
async fn a_feature_off_cross_tool_restore_drops_image_space_task_overrides() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    // recalibrated at 180° (its backup: the 0° calibration); a task override picked at 180° relies
    // on the calibration record (codex C1)
    co::set_gate_for_test(180);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(180)).await;
    let backup = std::path::PathBuf::from(reply["backup"].as_str().unwrap());
    let w = cmd(&mut r, "/api/v1/grasp/setup", json!({"tasks": {"cup": {"overrides": {"grip_pixel_norm": [0.5, 0.7]}}}, "generation": {"instance_id": "x", "frame_seq": 1}})).await;
    assert_eq!(w["type"], "command_ack", "{w}");
    // the feature off: a cross-tool restore of the 0° backup
    co::disable_gate();
    let mut m: Value = serde_json::from_str(&std::fs::read_to_string(backup.join("manifest.json")).unwrap()).unwrap();
    m["tool_id"] = json!("another-tool");
    m["tool_config_digest"] = json!("v1:another");
    std::fs::write(backup.join("manifest.json"), m.to_string()).unwrap();
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": backup.file_name().unwrap().to_str().unwrap()})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert!(reply.get("dropped_task_overrides").is_none(), "feature-off reply shape: {reply}");
    // on again at 0° (image turned back elsewhere): the 180° override is not planned with
    co::set_gate_for_test(0);
    match plan(&r, grasp_body(json!({"task": "cup"}))).await {
        Ok(s) => assert_ne!(s.grip_pixel_norm, [0.5, 0.7], "the feature-off override was planned with"),
        Err(e) => assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}"),
    }
    co::disable_gate();
}

/// fix13 1: a feature-off apply that leaves image-space task overrides marks the set unknown.
#[tokio::test]
async fn a_feature_off_apply_keeping_task_overrides_marks_the_set_unknown() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    let task = json!({"tasks": {"cup": {"overrides": {"grip_pixel_norm": [0.5, 0.7]}}}, "generation": {"instance_id": "x", "frame_seq": 1}});
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", task).await["type"], "command_ack");
    co::disable_gate();
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    assert!(g.tasks["cup"].overrides.contains_key("grip_pixel_norm"), "feature off keeps it (1.6.7)");
    assert_eq!(g.image_orientation, Some(co::UNKNOWN_RECORD));
}

/// fix13 2: an orientation key in a calibration.json without camera calibration (hand-edited) does
/// not stand for a pick: the pick carries its own record.
#[tokio::test]
async fn a_pick_records_its_orientation_when_no_camera_calibration_is_stored() {
    use armd::camera_orientation as co;
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    sup.inner().write().await.set_calibration(Some(CalibrationFile { orientation: Some(0), ..Default::default() }));
    let mut r = rig_sup(Arc::new(sup), |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(r.sup.published_config().await.unwrap().calibration.as_ref().and_then(|c| c.orientation), Some(0));
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(180);
    let w = cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78], "generation": {"instance_id": "x", "frame_seq": 1}})).await;
    assert_eq!(w["type"], "command_ack", "{w}");
    assert_eq!(r.sup.published_config().await.unwrap().grasp_setup().unwrap().image_orientation, Some(180));
    assert_eq!(plan(&r, grasp_body(json!({}))).await.expect("planned at 180").grip_pixel_norm, [0.5, 0.78]);
    co::set_gate_for_test(0);
    assert!(plan(&r, grasp_body(json!({}))).await.unwrap_err().contains("CALIBRATION_ORIENTATION_MISMATCH"));
    co::disable_gate();
}

#[test]
fn an_unknown_record_refusal_names_the_cause_neutrally() {
    use armd::camera_orientation as co;
    co::set_gate_for_test(0);
    let v = co::view().expect("view");
    let e = co::check_calibration(&v, Some(co::UNKNOWN_RECORD), true).unwrap_err();
    let armd::supervisor::ArmError::Detailed { message, details, .. } = e else { panic!("{e:?}") };
    assert_eq!(message, "The image orientation of the stored camera calibration is unknown. Remove the camera calibration and recalibrate.");
    assert_eq!(details["message_zh"], "已存相机标定的画面方向未知。请移除相机标定并重新标定。");
    co::disable_gate();
}

/// fix14: the committed calibration revision is in the observation and the schema (next to the
/// camera mount it belongs to), with and without the feature; a second apply with another
/// quaternion at the same orientation moves it.
#[tokio::test]
async fn the_calibration_revision_moves_with_each_apply_in_observation_and_schema() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest): retire route
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let cap = json!({"orientation": 0, "generations": [{"instance_id": "sim", "frame_seq": 1}]});
    let apply = |q| { let mut b = apply_body_q(false, q); b["capture"] = cap.clone(); b };
    let revs = |r: &Rig| {
        let sup = r.sup.clone();
        async move {
            let obs = serde_json::to_value(sup.observation().await.unwrap()).unwrap();
            let schema = serde_json::to_value(sup.schema().await.unwrap()).unwrap();
            (obs["calibration_revision"].as_u64().expect("observation calibration_revision"),
             schema["calibration_revision"].as_u64().expect("schema calibration_revision"),
             schema["camera_mount"]["q_end_cam"].clone())
        }
    };
    let (o0, s0, _) = revs(&r).await;
    assert_eq!(o0, s0);
    co::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply(q_tilt(-15.0))).await["type"], "command_ack");
    let (o1, s1, m1) = revs(&r).await;
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply(q_tilt(-20.0))).await["type"], "command_ack");
    let (o2, s2, m2) = revs(&r).await;
    assert!(o0 < o1 && o1 < o2, "{o0} {o1} {o2}");
    assert_eq!((s1, s2), (o1, o2), "the schema's mount is of the observed revision");
    assert_ne!(m1, m2);
    // a retire moves it as well
    assert_eq!(cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await["type"], "command_ack");
    let (o3, s3, _) = revs(&r).await;
    assert!(o3 > o2 && s3 == o3, "{o3} {s3}");
    // without the feature too
    co::disable_gate();
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_body_q(false, q_tilt(-25.0))).await["type"], "command_ack");
    let (o4, s4, _) = revs(&r).await;
    assert!(o4 > o3 && s4 == o4, "{o4} {s4}");
}

/// fix14 (Fable backlog 1): a feature-off cross-tool restore whose camera cannot place the live
/// grip point marks the setup unknown instead of planning that point under the backup's record.
#[tokio::test]
async fn a_feature_off_cross_tool_restore_with_an_unplaceable_grip_point_is_unknown() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let apply = |q, rot: u16| { let mut b = apply_body_q(false, q); b["capture"] = json!({"orientation": rot, "generations": [{"instance_id": "sim", "frame_seq": 1}]}); b };
    // a v8 calibration at 0° (its camera does not see the jaws), then one at 180° whose backup holds it
    co::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply(v8_q(), 0)).await["type"], "command_ack");
    co::set_gate_for_test(180);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply(q_tilt(-15.0), 180)).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    let backup = std::path::PathBuf::from(reply["backup"].as_str().unwrap());
    let grip180 = r.sup.published_config().await.unwrap().grasp_setup().unwrap().grip_pixel_norm;
    // the feature off: a cross-tool restore of the 0° backup keeps the 180° grip point
    co::disable_gate();
    let mut m: Value = serde_json::from_str(&std::fs::read_to_string(backup.join("manifest.json")).unwrap()).unwrap();
    m["tool_id"] = json!("another-tool");
    m["tool_config_digest"] = json!("v1:another");
    std::fs::write(backup.join("manifest.json"), m.to_string()).unwrap();
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": backup.file_name().unwrap().to_str().unwrap()})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    assert_eq!(g.grip_pixel_norm, grip180, "feature off keeps the grip point (1.6.7)");
    // on again at 0°: not planned with the 180° grip point
    co::set_gate_for_test(0);
    match plan(&r, grasp_body(json!({}))).await {
        Ok(s) => assert_ne!(s.grip_pixel_norm, grip180, "the 180° grip point was planned with"),
        Err(e) => assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}"),
    }
    co::disable_gate();
}

#[tokio::test]
async fn retire_without_hand_eye_calibration_keeps_the_touched_table_height() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let mut r = rig().await;
    co::set_gate_for_test(0);
    // table height set directly (as "Use current TCP height" does), grip point picked
    let w = cmd(&mut r, "/api/v1/grasp/setup", json!({"table_z_m": 0.031, "grip_pixel_norm": [0.5, 0.78], "generation": {"instance_id": "x", "frame_seq": 1}})).await;
    assert_eq!(w["type"], "command_ack", "{w}");
    assert_eq!(cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await["type"], "command_ack");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    let profile = armd::ArmConfig::rebot_dm().grasp.unwrap_or_default();
    // fix10 2: no calibration produced the table height or the focal lengths: they stay
    assert_eq!((g.table_z_m, g.fx_px, g.grip_pixel_norm), (0.031, profile.fx_px, profile.grip_pixel_norm));
    co::disable_gate();
}

#[tokio::test]
async fn a_feature_off_image_space_write_marks_the_record_unknown() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    co::set_gate_for_test(180);
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78], "generation": {"instance_id": "x", "frame_seq": 1}})).await["type"], "command_ack");
    assert_eq!(r.sup.published_config().await.unwrap().grasp_setup().unwrap().image_orientation, Some(180));
    co::disable_gate(); // the feature off
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.6]})).await["type"], "command_ack");
    // CO-D5 (replaces fix10 6's None): unknown, never a legacy record
    assert_eq!(r.sup.published_config().await.unwrap().grasp_setup().unwrap().image_orientation, Some(co::UNKNOWN_RECORD));
}

#[tokio::test]
async fn update_setup_follows_the_image_space_rules() {
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    let mut inner = sup.inner().write().await;
    // fix10 7: the record is armd's, also on this path
    assert!(grasp::update_setup(&mut inner, &json!({"image_orientation": 180})).is_err());
    armd::camera_orientation::set_gate_for_test(0);
    let e = grasp::update_setup(&mut inner, &json!({"grip_pixel_norm": [0.5, 0.7]})).unwrap_err();
    assert!(format!("{e:?}").contains("CAMERA_GENERATION_REQUIRED"), "{e:?}");
    let s = grasp::update_setup(&mut inner, &json!({"grip_pixel_norm": [0.5, 0.7], "generation": {"instance_id": "x", "frame_seq": 1}})).unwrap();
    assert_eq!(s.image_orientation, Some(0));
    // fix11 5: the prepared update holds the camera-setup use until it is committed or dropped
    let prepared = grasp::prepare_setup_update(&inner, &json!({"grip_pixel_norm": [0.5, 0.65], "generation": {"instance_id": "x", "frame_seq": 2}}), None, false).unwrap();
    assert!(matches!(armd::vision_detector::camera_restart_busy(), Some(armd::vision_detector::CameraRestartBusy::CameraSetup)));
    grasp::commit_setup_update(&mut inner, prepared).unwrap();
    assert!(armd::vision_detector::camera_restart_busy().is_none());
    armd::camera_orientation::disable_gate();
}

#[tokio::test]
async fn an_apply_at_0_keeps_legacy_task_overrides() {
    use armd::camera_orientation as co;
    // a task override from before 1.6.8 (the setup file has no record), before the one-time migration
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("legacy_setup.json");
    std::fs::write(&path, json!({"tasks": {"cup": {"overrides": {"grip_pixel_norm": [0.5, 0.7]}}}}).to_string()).unwrap();
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    grasp::load_into(&sup, &path).await;
    let mut r = rig_sup(Arc::new(sup), |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await;
    assert_eq!((reply["type"].as_str(), reply["dropped_task_overrides"].clone()), (Some("command_ack"), json!([])), "{reply}");
    // fix10 5: legacy counts as 0° (R2), the first recalibration at 0° keeps the task's aim
    assert_eq!(plan(&r, grasp_body(json!({"task": "cup"}))).await.expect("planned").grip_pixel_norm, [0.5, 0.7]);
    co::disable_gate();
}


#[tokio::test]
async fn a_profile_equal_task_override_still_binds_the_task_to_its_orientation() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let profile = armd::ArmConfig::rebot_dm().grasp.unwrap_or_default();
    co::set_gate_for_test(0);
    let w = json!({"tasks": {"cup": {"overrides": {"grip_pixel_norm": profile.grip_pixel_norm}}}, "generation": {"instance_id": "x", "frame_seq": 1}});
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", w).await["type"], "command_ack");
    assert!(plan(&r, grasp_body(json!({"task": "cup"}))).await.is_ok());
    // fix10 4: after an external turn the task is refused, although its value equals the profile's
    co::set_gate_for_test(180);
    let e = plan(&r, grasp_body(json!({"task": "cup"}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    co::disable_gate();
}

#[tokio::test]
async fn startup_sync_keeps_the_fields_a_partly_loaded_setup_file_holds() {
    // the real startup order: grasp_setup.json, then calibration.json (with its own table height)
    let dir = tempfile::tempdir().unwrap();
    let (setup, cal) = (dir.path().join("grasp_setup.json"), dir.path().join("calibration.json"));
    std::fs::write(&cal, serde_json::to_string(&calib_file(q_tilt(-15.0))).unwrap()).unwrap(); // table_z_m 0.01
    let start = |text: String| { let (setup, cal) = (setup.clone(), cal.clone()); async move {
        std::fs::write(&setup, text).unwrap();
        let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
        grasp::load_into(&sup, &setup).await;
        calibration::load_into(&sup, &cal, Some(&setup)).await.unwrap();
        let g = sup.inner().read().await.grasp_setup().unwrap();
        g
    } };
    // fix10 3: one bad key: the file's table height survives the camera sync
    let g = start(json!({"table_z_m": 0.031, "no_such_field": 1}).to_string()).await;
    assert_eq!(g.table_z_m, 0.031);
    // a file that does not load at all: the sync sets the calibration's table height
    let g = start("not json".into()).await;
    assert_eq!(g.table_z_m, 0.01);
}


#[tokio::test]
async fn a_cross_tool_restore_resets_a_grip_point_its_camera_cannot_place() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    let cap = json!({"orientation": 0, "generations": [{"instance_id": "sim", "frame_seq": 1}]});
    let apply = |q| { let mut b = apply_body_q(false, q); b["capture"] = cap.clone(); b };
    // a v8 calibration (the jaw point is outside the image), then another one: the second apply's
    // backup holds the v8 calibration
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply(v8_q())).await["type"], "command_ack");
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply(q_tilt(-15.0))).await;
    let backup = std::path::PathBuf::from(reply["backup"].as_str().unwrap());
    // a grip point picked now; the backup is made another tool's (cross-tool restore keeps the live setup)
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78], "generation": {"instance_id": "x", "frame_seq": 1}})).await["type"], "command_ack");
    let mut m: Value = serde_json::from_str(&std::fs::read_to_string(backup.join("manifest.json")).unwrap()).unwrap();
    m["tool_id"] = json!("another-tool");
    m["tool_config_digest"] = json!("v1:another");
    std::fs::write(backup.join("manifest.json"), m.to_string()).unwrap();
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": backup.file_name().unwrap().to_str().unwrap()})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    assert!(reply["dropped_task_overrides"].is_array(), "fix11 3: a cross-tool restore reports its strip: {reply}");
    // fix10 1: the planned aim is not the old pick
    assert_eq!(plan(&r, grasp_body(json!({}))).await.expect("planned").grip_pixel_norm, [0.5, 0.5]);
    co::disable_gate();
}

#[tokio::test]
async fn a_feature_off_edit_makes_the_set_unknown_across_the_off_on_transition() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(180);
    let w = json!({"grip_pixel_norm": [0.52, 0.55], "tasks": {"cup": {"overrides": {"grip_pixel_norm": [0.5, 0.8]}}}, "generation": {"instance_id": "x", "frame_seq": 1}});
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", w).await["type"], "command_ack");
    // the feature off, the image turned to 0°, only the base grip point edited
    co::disable_gate();
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.6]})).await["type"], "command_ack");
    // CO-D5: re-enabled at 0°, the untouched 180° task override is not read as legacy 0°
    co::set_gate_for_test(0);
    let e = plan(&r, grasp_body(json!({"task": "cup"}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    let e = plan(&r, grasp_body(json!({}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    co::disable_gate();
}

#[tokio::test]
async fn a_corrupt_setup_stamp_loads_as_unknown_and_keeps_the_table_height() {
    use armd::camera_orientation as co;
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("grasp_setup.json");
    std::fs::write(&path, json!({"grip_pixel_norm": [0.5, 0.78], "table_z_m": 0.031, "image_orientation": "upside down"}).to_string()).unwrap();
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    grasp::load_into(&sup, &path).await;
    let g = sup.inner().read().await.grasp_setup().unwrap();
    assert_eq!((g.table_z_m, g.image_orientation), (0.031, Some(co::UNKNOWN_RECORD)), "independent field kept, stamp unknown");
    // planned at 0°: refused (an absent stamp would have been legacy 0°)
    let mut r = rig_sup(Arc::new(sup), |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    let pc = r.sup.published_config().await.unwrap();
    // the loaded pick counts as camera calibration also after the RT executor took over (the
    // detached shell no longer resets the profile grip point)
    assert!(pc.camera_calibration_present());
    let e = plan(&r, grasp_body(json!({}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    co::disable_gate();
}

#[tokio::test]
async fn the_one_time_migration_records_0_then_a_missing_record_is_unknown() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let dir = tempfile::tempdir().unwrap();
    let (cal, setup) = (dir.path().join("calibration.json"), dir.path().join("grasp_setup.json"));
    std::fs::write(&cal, serde_json::to_string(&calib_file(q_tilt(-15.0))).unwrap()).unwrap(); // no record
    std::fs::write(&setup, json!({"grip_pixel_norm": [0.5, 0.7]}).to_string()).unwrap(); // a legacy pick, no record
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    grasp::load_into(&sup, &setup).await;
    calibration::load_into(&sup, &cal, Some(&setup)).await.unwrap();
    co::migrate::migrate_on_start(&sup, &cal, &setup, Some(true), true, true).await;
    // first start at 0°: both records written, the marker exists
    assert!(co::migrate::marker_path(&cal).exists() && co::migrate::migrated());
    let file: Value = serde_json::from_str(&std::fs::read_to_string(&cal).unwrap()).unwrap();
    let gs: Value = serde_json::from_str(&std::fs::read_to_string(&setup).unwrap()).unwrap();
    assert_eq!((file["orientation"].clone(), gs["image_orientation"].clone()), (json!(0), json!(0)));
    // after the migration a missing record is unknown, also at 0°
    assert_eq!(co::resolve_record(None, 0), None);
    assert_eq!(co::calibration_info(None, true, 0).orientation, None);
}

/// fix12 3: a legacy start whose migration does not finish leaves no marker, and for the rest of
/// that process a missing record is unknown (never legacy 0°).
async fn legacy_start(image_deg0: Option<bool>, stamps_allowed: bool, fault_marker: bool) -> (tempfile::TempDir, std::path::PathBuf, std::path::PathBuf) {
    use armd::camera_orientation as co;
    let dir = tempfile::tempdir().unwrap();
    let (cal, setup) = (dir.path().join("calibration.json"), dir.path().join("grasp_setup.json"));
    std::fs::write(&cal, serde_json::to_string(&calib_file(q_tilt(-15.0))).unwrap()).unwrap(); // no record
    std::fs::write(&setup, json!({"grip_pixel_norm": [0.5, 0.7]}).to_string()).unwrap();
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    grasp::load_into(&sup, &setup).await;
    calibration::load_into(&sup, &cal, Some(&setup)).await.unwrap();
    if fault_marker { armd::persist::arm_test_atomic_dir_sync_eio(co::migrate::marker_path(&cal)); }
    co::migrate::migrate_on_start(&sup, &cal, &setup, image_deg0, stamps_allowed, true).await;
    (dir, cal, setup)
}

#[tokio::test]
async fn a_failed_marker_write_leaves_no_marker_and_a_missing_record_unknown() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let (_d, cal, _) = legacy_start(Some(true), true, true).await;
    assert!(!co::migrate::marker_path(&cal).exists(), "the next start retries");
    assert!(co::migrate::migrated(), "legacy inference ended with the start");
    assert_eq!(co::resolve_record(None, 0), None);
}

#[tokio::test]
async fn an_unreadable_camera_conf_writes_nothing_and_a_missing_record_is_unknown() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let (_d, cal, setup) = legacy_start(None, true, false).await;
    assert!(!co::migrate::marker_path(&cal).exists());
    let file: Value = serde_json::from_str(&std::fs::read_to_string(&cal).unwrap()).unwrap();
    let gs: Value = serde_json::from_str(&std::fs::read_to_string(&setup).unwrap()).unwrap();
    assert!(file["orientation"].is_null() && gs["image_orientation"].is_null(), "no stamp");
    assert!(co::migrate::migrated());
    assert_eq!(co::resolve_record(None, 0), None);
}

#[tokio::test]
async fn a_quarantined_start_writes_nothing_and_a_missing_record_is_unknown() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let (_d, cal, _) = legacy_start(Some(true), false, false).await;
    assert!(!co::migrate::marker_path(&cal).exists());
    let file: Value = serde_json::from_str(&std::fs::read_to_string(&cal).unwrap()).unwrap();
    assert!(file["orientation"].is_null());
    assert!(co::migrate::migrated());
    assert_eq!(co::resolve_record(None, 0), None);
}

#[tokio::test]
async fn a_feature_off_cross_tool_restore_keeps_the_principal_point() {
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await; // feature off
    let backup = std::path::PathBuf::from(reply["backup"].as_str().unwrap());
    let cxy = |g: armd::grasp::GraspSetup| (g.cx_px, g.cy_px);
    let before = cxy(r.sup.published_config().await.unwrap().grasp_setup().unwrap());
    assert!(before.0.is_some(), "the apply calibrated the principal point");
    let mut m: Value = serde_json::from_str(&std::fs::read_to_string(backup.join("manifest.json")).unwrap()).unwrap();
    m["tool_id"] = json!("another-tool");
    m["tool_config_digest"] = json!("v1:another");
    std::fs::write(backup.join("manifest.json"), m.to_string()).unwrap();
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": backup.file_name().unwrap().to_str().unwrap()})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    // fix12 5: as 1.6.7 without the feature, the principal point follows the written intrinsics
    let after = cxy(g);
    assert!(after.0.is_some() && after.1.is_some(), "{after:?}");
}

#[tokio::test]
async fn without_the_feature_get_grasp_setup_has_no_orientation_record() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::disable_gate();
    let ack = cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78]})).await;
    assert_eq!(ack["type"], "command_ack");
    assert!(ack["setup"].get("image_orientation").is_none(), "fix13 4: the ACK as the GET: {}", ack["setup"]);
    // the unknown mark is kept (memory and file) for a later feature-on start ...
    assert_eq!(r.sup.published_config().await.unwrap().grasp_setup().unwrap().image_orientation, Some(co::UNKNOWN_RECORD));
    // ... but the reply has the 1.6.7 shape (fix12 6)
    let get = || async { reqwest::get(format!("http://{}/api/v1/grasp/setup", r.addr)).await.unwrap().json::<Value>().await.unwrap() };
    let v = get().await;
    assert!(v["setup"].get("image_orientation").is_none(), "{}", v["setup"]);
    assert_eq!(v["setup"]["grip_pixel_norm"], json!([0.5, 0.78]));
    co::set_gate_for_test(0);
    assert_eq!(get().await["setup"]["image_orientation"], json!(co::UNKNOWN_RECORD), "shown with the feature");
    co::disable_gate();
}

#[test]
fn the_setup_validation_names_the_unknown_record() {
    let mut g = armd::grasp::GraspSetup::default();
    for r in [0, 180, armd::camera_orientation::UNKNOWN_RECORD] {
        g.image_orientation = Some(r);
        assert!(g.validate().is_ok(), "{r}");
    }
    g.image_orientation = Some(90);
    let e = g.validate().unwrap_err();
    assert!(e.contains("0, 180 or 1 (unknown"), "fix12 7: {e}");
}

#[tokio::test]
async fn the_migration_does_not_rewrite_a_partly_loaded_grasp_setup() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let dir = tempfile::tempdir().unwrap();
    let (cal, setup) = (dir.path().join("calibration.json"), dir.path().join("grasp_setup.json"));
    std::fs::write(&cal, serde_json::to_string(&calib_file(q_tilt(-15.0))).unwrap()).unwrap();
    let text = json!({"grip_pixel_norm": [0.5, 0.7], "table_z_m": "high"}).to_string(); // one field does not load
    std::fs::write(&setup, &text).unwrap();
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    let whole = grasp::load_into(&sup, &setup).await;
    assert!(!whole);
    calibration::load_into(&sup, &cal, Some(&setup)).await.unwrap();
    co::migrate::migrate_on_start(&sup, &cal, &setup, Some(true), true, whole).await;
    assert_eq!(std::fs::read_to_string(&setup).unwrap(), text, "the file keeps the dropped field for the user");
    assert_eq!(sup.inner().read().await.grasp_setup().unwrap().image_orientation, None);
    let file: Value = serde_json::from_str(&std::fs::read_to_string(&cal).unwrap()).unwrap();
    assert_eq!(file["orientation"], json!(0), "the calibration is still migrated");
    assert!(co::migrate::marker_path(&cal).exists());
}

#[tokio::test]
async fn retire_keeps_a_table_height_touched_after_the_calibration() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let cfg = armd::ArmConfig::rebot_dm();
    let (lo, hi): ([f64; 6], [f64; 6]) = (std::array::from_fn(|i| f64::from(cfg.limits[i].min_position)), std::array::from_fn(|i| f64::from(cfg.limits[i].max_position)));
    let q_seed = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];
    let down = k::rpy_to_r(0.0, std::f64::consts::FRAC_PI_2, 0.0);
    // TCP touch at about 0.12 m: the camera above it still sees the grasp plane (fix13 7)
    let sol = cfg.arm_model.solve_dls(&k::Pose::new(down, [0.25, 0.0, 0.12]), &q_seed, &lo, &hi, k::PAR.w);
    assert!(sol.ok);
    let q: Vec<f32> = sol.q.iter().map(|&v| v as f32).chain([0.0]).collect();
    let sup = ArmSupervisor::new(cfg.clone());
    { let mut i = sup.inner().write().await; (i.measured_positions, i.commanded_positions, i.target_positions) = (q.clone(), q.clone(), q); }
    let mut r = rig_sup(Arc::new(sup), |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack"); // board table 0.012
    // a later TCP touch (fix12 8): the arm stands tool vertical, jaws closed (set before the executor starts)
    let touch = cmd(&mut r, "/api/v1/grasp/setup", json!({"table_z_from_tcp": true})).await;
    assert_eq!(touch["type"], "command_ack", "{touch}");
    let touched = touch["setup"]["table_z_m"].as_f64().unwrap();
    assert!((touched - 0.012).abs() > 1e-3, "the touch differs from the board table: {touched}");
    assert_eq!(cmd(&mut r, "/api/v1/calibration/retire", json!({"confirm": true})).await["type"], "command_ack");
    // fix11 2: the planned contact height is the touched one; the calibration's focal lengths went
    let s = plan(&r, grasp_body(json!({}))).await.expect("planned");
    let profile = cfg.grasp.unwrap_or_default();
    assert_eq!((s.table_z_m, s.fx_px), (touched, profile.fx_px));
    // fix13 7: the planned target lies on the grasp plane above the touched table
    let mut stamp = r.sup.capture_admission_stamp();
    stamp.connection_id = 1;
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(&r.sup, stamp, std::time::Instant::now() + Duration::from_secs(10)).await.unwrap();
    let mut pend = grasp::prepare_from_snapshot(&snap, &grasp_body(json!({})), stamp.estop_epoch).unwrap();
    // captured from a pose 0.30 m up with the (profile) camera looking down; at the touch pose
    // the camera is at the table
    let cam = grasp::CamModel::resolved(&pend.input.arm, &pend.request.setup, &pend.input.cam, &pend.request.view);
    let view = cfg.arm_model.solve_dls(&k::Pose::new(grasp::camera_down(&down, &cam.rec), [0.22, 0.0, 0.30]), &q_seed, &lo, &hi, k::PAR.w);
    assert!(view.ok);
    pend.input.q0 = view.q;
    if let Some(sh) = pend.shared.as_mut() { sh.snapshot.input.q0 = view.q; }
    let planned = grasp::plan(pend).expect("planned grasp");
    assert!((planned.target[2] - (touched + s.grasp_height_m)).abs() < 1e-9, "contact target z {} vs touched {touched}", planned.target[2]);
    co::disable_gate();
}

#[tokio::test]
async fn a_cross_tool_restore_of_a_backup_without_camera_calibration_leaves_no_principal_point() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    // the first apply's backup holds the state before it: no camera calibration
    let reply = cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await;
    let backup = std::path::PathBuf::from(reply["backup"].as_str().unwrap());
    // fix12 5: the image-space set picked since then (grip point, task override) also goes
    let gen = json!({"instance_id": "x", "frame_seq": 1});
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.52, 0.55], "tasks": {"cup": {"overrides": {"grip_pixel_norm": [0.5, 0.7]}}}, "generation": gen})).await["type"], "command_ack");
    let mut m: Value = serde_json::from_str(&std::fs::read_to_string(backup.join("manifest.json")).unwrap()).unwrap();
    m["tool_id"] = json!("another-tool");
    m["tool_config_digest"] = json!("v1:another");
    std::fs::write(backup.join("manifest.json"), m.to_string()).unwrap();
    let reply = cmd(&mut r, "/api/v1/calibration/restore", json!({"backup": backup.file_name().unwrap().to_str().unwrap()})).await;
    assert_eq!(reply["type"], "command_ack", "{reply}");
    let g = r.sup.published_config().await.unwrap().grasp_setup().unwrap();
    assert_eq!((g.cx_px, g.cy_px), (None, None), "fix11 4");
    let (grip, tilt) = co::profile_grip_state().unwrap();
    assert_eq!(g.grip_pixel_norm, grip, "fix12 5: the profile grip point");
    if let Some(t) = tilt { assert!((g.camera_tilt_deg - t).abs() < 1e-6, "fix12 5: the profile tilt, got {}", g.camera_tilt_deg); }
    assert!(!co::calibration_present(None, Some(&g)), "nothing image-space left");
    assert!(reply["dropped_task_overrides"].as_array().unwrap().contains(&json!("cup.grip_pixel_norm")), "{reply}");
    // nothing image-space left that a 180° image would refuse as unknown
    co::set_gate_for_test(180);
    assert!(plan(&r, grasp_body(json!({}))).await.is_ok());
    co::disable_gate();
}

#[tokio::test]
async fn a_malformed_calibration_stamp_is_unknown_and_keeps_the_rest_of_the_file() {
    use armd::camera_orientation as co;
    let dir = tempfile::tempdir().unwrap();
    let cal = dir.path().join("calibration.json");
    let mut file = serde_json::to_value(calib_file(q_tilt(-15.0))).unwrap();
    file["kinematics"] = kin_value();
    file["orientation"] = json!("180");
    std::fs::write(&cal, file.to_string()).unwrap();
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
    calibration::load_into(&sup, &cal, None).await.unwrap();
    {
        let inner = sup.inner().read().await;
        let c = inner.calibration.as_ref().expect("the calibration stays");
        // fix12 2: the stamp alone is unknown; the hand-eye calibration and the kinematic correction load
        assert_eq!((c.orientation, c.camera_mount.q_end_cam.is_some(), c.kinematics.is_some()), (Some(co::UNKNOWN_RECORD), true, true));
    }
    let mut r = rig_sup(Arc::new(sup), |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    let e = plan(&r, grasp_body(json!({}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    co::disable_gate();
}

#[tokio::test]
async fn a_feature_off_pick_is_not_masked_by_the_hand_eye_record() {
    use armd::camera_orientation as co;
    let mut r = rig().await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    assert_eq!(cmd(&mut r, "/api/v1/calibration/apply", apply_at(0)).await["type"], "command_ack"); // record 0
    // the feature off; the image turned to 180° elsewhere; a grip point picked there
    co::disable_gate();
    assert_eq!(cmd(&mut r, "/api/v1/grasp/setup", json!({"grip_pixel_norm": [0.5, 0.78]})).await["type"], "command_ack");
    // fix12 1: on again at 0°: the setup's unknown mark wins over the hand-eye record 0
    co::set_gate_for_test(0);
    let e = plan(&r, grasp_body(json!({}))).await.unwrap_err();
    assert!(e.contains("CALIBRATION_ORIENTATION_MISMATCH"), "{e}");
    co::disable_gate();
}

#[tokio::test]
async fn migration_neither_stamps_a_feature_off_pick_nor_a_feature_off_apply() {
    use armd::camera_orientation as co;
    std::env::set_var("ARMD_CAMERA_ORIENTATION", "on"); // own process (nextest)
    let start = |cal_json: Value, setup_json: Value| async move {
        let dir = tempfile::tempdir().unwrap();
        let (cal, setup) = (dir.path().join("calibration.json"), dir.path().join("grasp_setup.json"));
        std::fs::write(&cal, cal_json.to_string()).unwrap();
        std::fs::write(&setup, setup_json.to_string()).unwrap();
        let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
        grasp::load_into(&sup, &setup).await;
        calibration::load_into(&sup, &cal, Some(&setup)).await.unwrap();
        co::migrate::migrate_on_start(&sup, &cal, &setup, Some(true), true, true).await;
        let file: Value = serde_json::from_str(&std::fs::read_to_string(&cal).unwrap()).unwrap();
        (Arc::new(sup), file, dir)
    };
    let legacy = serde_json::to_value(calib_file(q_tilt(-15.0))).unwrap(); // no record
    // a legacy calibration plus a pick made with the feature off (the unknown mark): no 0° stamp
    let (sup, file, _d) = start(legacy.clone(), json!({"grip_pixel_norm": [0.5, 0.78], "image_orientation": co::UNKNOWN_RECORD})).await;
    assert!(file["orientation"].is_null(), "{file}");
    let mut r = rig_sup(sup, |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    assert!(plan(&r, grasp_body(json!({}))).await.unwrap_err().contains("CALIBRATION_ORIENTATION_MISMATCH"));
    co::disable_gate();
    drop(r);
    // a calibration applied with the feature off (explicit unknown): stays unknown at a first 0° start
    let mut off = legacy;
    off["orientation"] = json!(co::UNKNOWN_RECORD);
    let (sup, file, _d) = start(off, json!({})).await;
    assert_eq!(file["orientation"], json!(co::UNKNOWN_RECORD));
    let mut r = rig_sup(sup, |d| (d.join("calibration.json"), d.join("grasp_setup.json"))).await;
    assert_eq!(cmd(&mut r, "/api/v1/torque", json!({"enable": true})).await["type"], "command_ack");
    co::set_gate_for_test(0);
    assert!(plan(&r, grasp_body(json!({}))).await.unwrap_err().contains("CALIBRATION_ORIENTATION_MISMATCH"));
    co::disable_gate();
}
