
#[tokio::test]
async fn height_selection_follows_the_order_of_height_sources() {
    let probe_first = GraspSetup { camera_tilt_deg: 0.0, height_sources: vec![HeightSource::Probe, HeightSource::Depth], ..GraspSetup::default() };
    let a = run_to_end(&depth_rig(probe_first, metric_depth(), Some(35.0), None).await).await;
    assert_eq!((a.state.as_str(), a.height_source.as_deref()), ("done", Some("scale")), "{a:?}");
    assert!(a.probe_dz_m.is_some());
    // depth comes after the accepted probe: not evaluated, not reported
    assert_eq!(estimates(&a).iter().map(|e| e.0.as_str()).collect::<Vec<_>>(), ["scale"]);
    assert_eq!(a.depth_anchor, None);

    let depth_first = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), ..GraspSetup::default() };
    let a = run_to_end(&depth_rig(depth_first, metric_depth(), Some(35.0), None).await).await;
    assert_eq!((a.state.as_str(), a.height_source.as_deref()), ("done", Some("depth")), "{a:?}");
    assert_eq!(a.probe_dz_m, None);
    let e = estimates(&a);
    assert_eq!((e.len(), e[0].0.as_str(), e[0].2, e[0].3), (1, "depth:metric_table", true, false), "{e:?}");
}

#[tokio::test]
async fn prior_decides_when_the_probe_is_disabled() {
    let (rig, s) = height_rig(0.08, json!({"height_probe_m": 0.0, "height_sources": ["probe", "prior"], "height_priors": {"CUP": 0.08}})).await;
    let (a, close_z) = run_grasp_close_z(&rig).await;
    println!("prior: {} {:?}, {:?} {:?}, close {:?}, TCP z at close {close_z:.4}, estimates {:?}", a.state, a.code, a.height_source, a.object_height_m, a.close_height_m, a.height_estimates);
    assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
    assert_eq!((a.height_source.as_deref(), a.object_height_m, a.height_reason.as_deref()), (Some("prior"), Some(0.08), None));
    assert!((f64::from(a.close_height_m.unwrap()) - 0.04).abs() < 1e-6, "{a:?}");
    assert!((close_z - (s.table_z_m + 0.04)).abs() < 2e-3, "TCP at the close height: {close_z}");
    assert_eq!(estimates(&a), [
        ("depth".to_string(), None, false, true, Some("unavailable".to_string())),
        ("probe".to_string(), None, false, false, Some("disabled".to_string())),
        ("prior".to_string(), Some(0.08), true, false, None),
    ]);
}

#[tokio::test]
async fn record_only_too_tall_prior_is_ignored() {
    let (rig, _) = height_rig(0.08, json!({"height_record": ["depth", "prior"], "height_priors": {"cup": 0.3}})).await;
    let (a, _) = run_grasp_close_z(&rig).await;
    assert_eq!((a.state.as_str(), a.holding, a.height_source.as_deref()), ("done", Some(true), Some("scale")), "{a:?}");
    let e = estimates(&a);
    assert_eq!(e[1], ("prior".to_string(), Some(0.3), false, true, Some("OBJECT_TOO_TALL".to_string())), "{e:?}");
    assert_eq!((e[2].0.as_str(), e[2].2), ("scale", true));
}

/// The depth_tall_object_fails_when_the_probe_cannot_measure scene with depth record-only: the
/// too-tall depth height does not veto the grasp, vertical probe skips on `border`, and height
/// falls back to `setup`; with known lens centre and only border-clipped views at the acquisition
/// pose (the border cuts the cross-section at the TCP), the live jaw gate takes the request box seen
/// at the scan pose (`width_source` `scan_view`; before the fallback: `NO_WIDTH_EVIDENCE`).
#[tokio::test]
async fn record_only_too_tall_depth_falls_back_to_the_setup_height() {
    let setup = GraspSetup { camera_tilt_deg: 0.0, approach_height_m: 0.10, height_probe_m: 0.04, ..GraspSetup::default() };
    let a = run_to_end(&depth_rig(setup, metric_depth(), None, Some(0.09)).await).await;
    println!("record-only tall depth: {} {:?}, {:?} {:?}, estimates {:?}", a.state, a.code, a.height_source, a.height_reason, a.height_estimates);
    assert_eq!(a.height_source.as_deref(), Some("setup"));
    assert_eq!(a.height_reason.as_deref(), Some("border"), "{a:?}");
    let e = estimates(&a);
    assert_eq!((e.len(), e[0].0.as_str(), e[0].2, e[0].3, e[0].4.as_deref()), (2, "depth:metric_table", false, true, Some("OBJECT_TOO_TALL")), "{e:?}");
    assert_eq!(e[1], ("probe".to_string(), None, false, false, Some("border".to_string())));
    assert_eq!(a.depth_anchor.as_deref(), Some("metric_table"));
    assert_eq!((a.state.as_str(), a.holding, a.width_source.as_deref()), ("done", Some(true), Some("scan_view")), "{a:?}");
}

#[tokio::test]
async fn record_only_too_tall_depth_unclipped_completes_and_enforces_width() {
    let setup = GraspSetup { camera_tilt_deg: -15.0, image_size_px: [640.0, 480.0], acquire_camera_down: grasp::AcquireCameraDown::Off, approach_height_m: 0.10, grasp_height_m: 0.025, height_probe_m: 0.04, ..GraspSetup::default() };
    let a = run_to_end(&depth_rig(setup.clone(), metric_depth(), None, Some(0.082)).await).await;
    assert_eq!((a.state.as_str(), a.height_source.as_deref(), a.height_reason.as_deref()), ("done", Some("setup"), Some("camera_not_vertical")), "{a:?}");
    let e = estimates(&a);
    assert_eq!((e.len(), e[0].0.as_str(), e[0].2, e[0].3, e[0].4.as_deref()), (2, "depth:metric_table", false, true, Some("OBJECT_TOO_TALL")), "{e:?}");
    assert_eq!(e[1], ("probe".to_string(), None, false, false, Some("camera_not_vertical".to_string())));
    assert_eq!(a.depth_anchor.as_deref(), Some("metric_table"));
    let narrow = GraspSetup { max_grasp_width_m: 0.02, ..setup };
    let a = run_to_end(&depth_rig(narrow, metric_depth(), Some(250.0), Some(0.082)).await).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("TOO_WIDE")), "{a:?}");
    assert!(a.grasp_width_m.is_some_and(|w| w > 0.02), "{a:?}");
}

#[tokio::test]
async fn stop_during_the_probe_ends_the_grasp_with_the_estimates_so_far() {
    let (rig, _) = height_rig(0.08, json!({})).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    wait_phase(&rig.sup, id, "probe", Some(true)).await;
    {
        let mut inner = rig.sup.inner().write().await;
        inner.stop_motion();
        inner.request_macro_stop();
    }
    let a = wait_done(&rig.sup, id, 5.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("cancelled", Some("STOPPED")), "{a:?}");
    assert_eq!(a.height_source, None);
    assert_eq!(estimates(&a), [("depth".to_string(), None, false, true, Some("unavailable".to_string()))]);
    assert_idle_after(&rig.sup, id).await;
}

/// Depth rig of `depth_oblique_ransac_skips_probe_and_grasps` with a setup patch.
async fn depth_estimates_rig(setup: GraspSetup, occluded_table: bool, metric_model: bool) -> Rig {
    let rig = rig(setup.clone(), Truth::same(), 20.0, [0.0, 0.0], false).await;
    let start_r = start_pose(&rig).await.r;
    let mut s = setup.clone();
    s.grip_pixel_norm = calibrate_grip(&rig, &setup, &start_r);
    rig.sup.inner().write().await.set_grasp_setup(s);
    rig.sim.per_request.store(true, Ordering::SeqCst);
    rig.sim.depth_available.store(true, Ordering::SeqCst);
    *rig.sim.width_px.lock().unwrap() = Some(40.0);
    *rig.sim.depth_sim.lock().unwrap() = Some(DepthSim {
        metric_model,
        a0: if metric_model { 1.0 } else { 2.7 },
        b0: if metric_model { 0.0 } else { 0.45 },
        occluded_table,
        occluded_above_z: None,
        depth_conf: Some(0.95),
        jaw_clear: Some(true),
        length_px: Some(65.0),
        drift_per_frame: false,
    });
    rig
}

fn entries(e: &[EstimateEntry]) -> Vec<(&str, bool, bool, Option<&str>)> {
    e.iter().map(|e| (e.source.as_str(), e.used, e.record_only, e.reason.as_deref())).collect()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn yaw_and_width_estimates_follow_the_source_order() {
    let base = GraspSetup { camera_tilt_deg: 0.0, height_sources: DEPTH_DECIDES.to_vec(), ..GraspSetup::default() };
    // default: the mask width decides; the depth yaw is recorded (the mock reports no depth angle)
    let default_case = {
        let setup = base.clone();
        async move {
            let rig = depth_estimates_rig(setup, false, false).await;
            let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
            let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
            println!("default: {} align {:?} yaw {:?} width {:?} grasp_width_m {:?}", a.state, a.align, a.yaw_estimates, a.width_estimates, a.grasp_width_m);
            assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
            assert_eq!(entries(&a.width_estimates), [("mask", true, false, None)]);
            assert_eq!(a.width_estimates[0].value, a.grasp_width_m);
            assert_eq!(entries(&a.yaw_estimates)[0], ("depth", false, true, Some("no_angle")));
            f64::from(a.grasp_width_m.unwrap())
        }
    };

    // width_sources [depth], width_record [mask]: the depth measurement's width decides (the detector's width
    // at the measured depth); the mask width is recorded
    let depth_case = {
        let setup = GraspSetup { width_sources: vec![grasp::WidthSource::Depth], width_record: vec![grasp::WidthSource::Mask], ..base };
        async move {
            let rig = depth_estimates_rig(setup, false, false).await;
            let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
            let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
            println!("depth first: {} width {:?} grasp_width_m {:?}", a.state, a.width_estimates, a.grasp_width_m);
            assert_eq!((a.state.as_str(), a.holding), ("done", Some(true)), "{a:?}");
            assert_eq!(entries(&a.width_estimates), [("mask", false, true, None), ("depth", true, false, None)]);
            f64::from(a.grasp_width_m.unwrap())
        }
    };

    let (mask_w, depth_w) = tokio::join!(default_case, depth_case);
    assert!((depth_w - mask_w).abs() < 0.01, "depth width {depth_w} vs mask width {mask_w}");
}

#[tokio::test]
async fn depth_entry_reports_why_there_is_no_measurement() {
    // a metric model with the table occluded: fewer than 3 table samples
    let setup = GraspSetup { camera_tilt_deg: 0.0, ..GraspSetup::default() };
    let rig = depth_estimates_rig(setup, true, true).await;
    let (id, _) = grasp::start(&rig.sup, rig.sup.capture_admission_stamp(), rig.sim.clone(), &tap(&rig).await).await.expect("grasp accepted");
    let a = wait_done(&rig.sup, id, 30.0, |_| {}).await;
    println!("occluded: {} height {:?}", a.state, a.height_estimates);
    assert_eq!(a.state, "done", "{a:?}");
    let dep = a.height_estimates.iter().find(|e| e.source.starts_with("depth")).expect("depth entry");
    assert_eq!((dep.source.as_str(), dep.reason.as_deref(), dep.record_only), ("depth", Some("too_few_samples"), true));
}

// ---- grasp tasks (GraspSetup.tasks, request `task`, TASK_UNSUPPORTED) ----

/// The setup with the documentation's example tasks: `cup` needs a segmentation model,
/// `flat` a metric depth model, `plain` needs nothing.
fn with_tasks(mut s: GraspSetup) -> GraspSetup {
    s.tasks = serde_json::from_value(json!({
        "cup": {"description": "upright cup, mask yaw", "requires": {"model_kind": "segment"},
                "overrides": {"yaw_sources": ["mask"], "height_priors": {"cup": 0.095}, "height_sources": ["probe", "prior"]}},
        "flat": {"description": "thin part, depth height", "requires": {"depth": "metric"},
                 "overrides": {"height_sources": ["depth", "probe"], "yaw_sources": ["mask", "depth", "box"]}},
        "plain": {"overrides": {"max_grasp_height_m": 0.05}}
    })).unwrap();
    s.validate().unwrap();
    s
}

/// [`ws_rig`] with the example tasks stored, the grip pixel calibrated and perception API 2.
async fn task_rig(setup_path: Option<std::path::PathBuf>) -> WsRig {
    let mut s = with_tasks(GraspSetup::default());
    let start = look_down_start(0.0, 0.24);
    let mut w = ws_rig_exec_from(s.clone(), Truth::same(), 0.0, start, [0.0, 0.0], setup_path).await;
    s.grip_pixel_norm = calibrate_grip(&w.rig, &s, &start.1.r);
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"grip_pixel_norm": s.grip_pixel_norm})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    w.rig.sim.per_request.store(true, Ordering::SeqCst);
    w
}

#[tokio::test]
async fn task_requirement_mismatch_rejects_the_command_without_motion() {
    let mut w = task_rig(None).await;
    *w.rig.sim.model_kind.lock().unwrap() = Some("detect".into());
    let q0 = w.rig.sup.get_observation().await.commanded_positions;
    // model_kind: a detection model for the segment task
    let mut body = tap(&w.rig).await;
    body["task"] = json!("cup");
    let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!((reply["type"].as_str(), reply["code"].as_str(), reply["status"].as_u64()), (Some("command_reject"), Some("TASK_UNSUPPORTED"), Some(422)), "{reply}");
    assert_eq!(reply["message"], "task cup needs model_kind segment, provider has detect", "{reply}");
    // depth: no depth pipeline, then a relative one, for the metric task
    body["task"] = json!("flat");
    let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(reply["code"], "TASK_UNSUPPORTED", "{reply}");
    assert!(reply["message"].as_str().unwrap().contains("no depth pipeline"), "{reply}");
    w.rig.sim.depth_available.store(true, Ordering::SeqCst);
    let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(reply["code"], "TASK_UNSUPPORTED", "{reply}");
    assert!(reply["message"].as_str().unwrap().contains("not metric"), "{reply}");
    // the in-process preflight rejects the same way
    let adm = w.rig.sup.capture_admission_stamp();
    let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(
        &w.rig.sup,
        adm,
        Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
    )
    .await
    .unwrap();
    let pending = grasp::prepare_from_snapshot(&snap, &body, snap.owner.authority.epoch).unwrap();
    let mut planned = grasp::plan(pending).unwrap();
    let err = armd::api::rest::ApiError::from(
        grasp::preflight(w.rig.sim.as_ref(), &mut planned)
            .await
            .unwrap_err(),
    );
    assert_eq!(err.code.as_deref(), Some("TASK_UNSUPPORTED"), "{err:?}");
    // one mode reading per command, no action, nothing moved
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 4);
    let obs = w.rig.sup.get_observation().await;
    assert!(obs.action.is_none(), "no action started: {:?}", obs.action);
    assert_eq!(obs.commanded_positions, q0, "no motion commanded");
    assert!(w.rig.sim.trigger_calls.lock().unwrap().is_empty(), "no detection triggered");
}

/// The detector slot empty: a provider that still reports `model.kind` `detect` (older
/// rebot-vision) does not satisfy a task that needs a model kind; depth-only tasks are not affected.
#[tokio::test]
async fn task_model_kind_without_a_loaded_detector_is_unsupported() {
    let mut w = task_rig(None).await;
    *w.rig.sim.model_kind.lock().unwrap() = Some("detect".into());
    w.rig.sim.no_yolo.store(true, Ordering::SeqCst);
    {
        let mut s = w.rig.sup.published_config().await.unwrap().grasp_setup().unwrap();
        s.tasks.insert("det".into(), serde_json::from_value(json!({"requires": {"model_kind": "detect"}})).unwrap());
        let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"tasks": s.tasks})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
    }
    let mut body = tap(&w.rig).await;
    for task in ["cup", "det"] {
        body["task"] = json!(task);
        let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
        assert_eq!((reply["code"].as_str(), reply["status"].as_u64()), (Some("TASK_UNSUPPORTED"), Some(422)), "{reply}");
        let kind = if task == "cup" { "segment" } else { "detect" };
        assert_eq!(reply["message"], format!("task {task} needs model_kind {kind}, provider has no detector loaded"), "{reply}");
    }
    assert!(w.rig.sup.get_observation().await.action.is_none(), "no action started");
    assert!(w.rig.sim.trigger_calls.lock().unwrap().is_empty(), "no detection triggered");
}

#[tokio::test]
async fn task_requirement_met_runs_to_done_with_the_task_in_status() {
    let mut w = task_rig(None).await;
    *w.rig.sim.model_kind.lock().unwrap() = Some("segment".into());
    let mut body = tap(&w.rig).await;
    body["task"] = json!("cup");
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let a = heartbeat_until_done(&mut w, ack["action_id"].as_u64().unwrap(), 60.0).await;
    assert_eq!((a["state"].as_str(), a["task"].as_str(), a["holding"].as_bool()), (Some("done"), Some("cup"), Some(true)), "{a}");
    // the task's overrides applied: yaw_sources [mask] (no box source), the probe decided the height
    let yaw: Vec<&str> = a["yaw_estimates"].as_array().unwrap().iter().map(|e| e["source"].as_str().unwrap()).collect();
    assert!(yaw.contains(&"mask") && !yaw.contains(&"box"), "{a}");
    assert_eq!(a["height_source"], "scale", "{a}");
    // the preflight's reading is reused: one per grasp
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 1);
}

#[tokio::test]
async fn grasp_without_a_task_reads_the_mode_once_and_has_no_task_field() {
    let mut w = task_rig(None).await;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", tap(&w.rig).await).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let a = heartbeat_until_done(&mut w, ack["action_id"].as_u64().unwrap(), 60.0).await;
    assert_eq!(a["state"], "done", "{a}");
    assert!(a.get("task").is_none(), "{a}");
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 1);
    // a task without requirements: no check before the ack, the orchestrator's one reading
    let mut body = tap(&w.rig).await;
    body["task"] = json!("plain");
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let id = ack["action_id"].as_u64().unwrap();
    let snap = w.rig.sup.fresh_snapshot(None).await.unwrap();
    let a = snap.obs.action.as_ref().unwrap();
    assert_eq!((a.id, a.task.as_deref()), (id, Some("plain")));
    let _ = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/motion/stop", json!({})).await;
    wait_done(&w.rig.sup, id, 5.0, |_| {}).await;
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 2);
}

#[tokio::test]
async fn task_requirement_on_a_legacy_provider_and_provider_down() {
    let mut w = task_rig(None).await;
    // an older detector: no /api/mode (no per-request pipelines, no mode API)
    w.rig.sim.per_request.store(false, Ordering::SeqCst);
    let mut body = tap(&w.rig).await;
    for (task, what) in [("cup", "model.kind"), ("flat", "depth")] {
        body["task"] = json!(task);
        let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
        assert_eq!(reply["code"], "TASK_UNSUPPORTED", "{reply}");
        assert!(reply["message"].as_str().unwrap().ends_with(&format!("provider does not report {what}")), "{reply}");
    }
    // provider unreachable: not a task failure; the grasp fails as without a task
    w.rig.sim.per_request.store(true, Ordering::SeqCst);
    w.rig.sim.mode_down.store(true, Ordering::SeqCst);
    let mut results = Vec::new();
    for task in [None, Some("cup")] {
        let mut b = tap(&w.rig).await;
        if let Some(t) = task { b["task"] = json!(t); }
        let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", b).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let a = wait_done(&w.rig.sup, ack["action_id"].as_u64().unwrap(), 5.0, |_| {}).await;
        results.push((a.state, a.code, a.message.clone()));
    }
    assert_eq!(results[0], results[1]);
    assert_eq!((results[0].0.as_str(), results[0].1.as_deref()), ("failed", Some("DETECTION_UNAVAILABLE")), "{results:?}");
    // 2 legacy checks + one reading per accepted grasp (the task's preflight reading is reused)
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 4);
}

#[tokio::test]
async fn task_request_errors_are_invalid_command() {
    let mut w = task_rig(None).await;
    let base = tap(&w.rig).await;
    let cases = [
        (json!({"task": "bogus"}), "unknown grasp task: bogus"),
        (json!({"task": 3}), "task must be a string"),
        (json!({"overrides": {"tasks": {}}}), "tasks cannot be overridden per request"),
        (json!({"task": "plain", "overrides": {"tasks": {}}}), "tasks cannot be overridden per request"),
        // the request's overrides make the task's setup invalid (plain: max_grasp_height_m 0.05)
        (json!({"task": "plain", "overrides": {"grasp_height_m": 0.055}}), "max_grasp_height_m"),
    ];
    for (extra, msg) in cases {
        let mut body = base.clone();
        for (k, v) in extra.as_object().unwrap() { body[k] = v.clone(); }
        let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
        assert_eq!((reply["code"].as_str(), reply["status"].as_u64()), (Some("INVALID_COMMAND"), Some(400)), "{reply}");
        assert!(reply["message"].as_str().unwrap().contains(msg), "{msg}: {reply}");
    }
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 0);
    assert!(w.rig.sup.get_observation().await.action.is_none());
}

#[tokio::test]
async fn dry_run_reports_the_task_requirement() {
    let mut w = task_rig(None).await;
    *w.rig.sim.model_kind.lock().unwrap() = Some("detect".into());
    let mut body = tap(&w.rig).await;
    body["dry_run"] = json!(true);
    // no task: no mode reading, no task fields
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!((res["type"].as_str(), res["reachable"].as_bool()), (Some("command_ack"), Some(true)), "{res}");
    assert!(res.get("task_supported").is_none(), "{res}");
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 0);
    // unsupported task: reachable stays the geometry's, one reading
    body["task"] = json!("cup");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!((res["reachable"].as_bool(), res["task_supported"].as_bool()), (Some(true), Some(false)), "{res}");
    assert_eq!(res["task_reason"], "task cup needs model_kind segment, provider has detect", "{res}");
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 1);
    // REST, no lease needed
    let c = reqwest::Client::new();
    let rest: Value = c.post(format!("http://{}/api/v1/action/grasp", w.addr)).json(&body).send().await.unwrap().json().await.unwrap();
    assert_eq!((rest["reachable"].as_bool(), rest["task_supported"].as_bool()), (Some(true), Some(false)), "{rest}");
    // supported task and a task without requirements (no reading)
    *w.rig.sim.model_kind.lock().unwrap() = Some("segment".into());
    let rest: Value = c.post(format!("http://{}/api/v1/action/grasp", w.addr)).json(&body).send().await.unwrap().json().await.unwrap();
    assert_eq!((rest["task_supported"].as_bool(), rest["task_reason"].is_null()), (Some(true), true), "{rest}");
    body["task"] = json!("plain");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(res["task_supported"], true, "{res}");
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 3);
    // an unknown task fails the dry run itself
    body["task"] = json!("bogus");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!((res["reachable"].as_bool(), res["code"].as_str()), (Some(false), Some("INVALID_COMMAND")), "{res}");
    assert!(res.get("task_supported").is_none(), "{res}");
    assert!(w.rig.sup.get_observation().await.action.is_none(), "dry runs start nothing");
}

#[tokio::test]
async fn grasp_tasks_through_the_setup_api_persist_and_reload() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("grasp_setup.json");
    let mut w = ws_rig(Some(path.clone())).await;
    let v: Value = reqwest::get(format!("http://{}/api/v1/grasp/setup", w.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(v["setup"]["tasks"], json!({}), "an empty task map is reported");
    // first insertion
    let tasks = serde_json::to_value(&with_tasks(GraspSetup::default()).tasks).unwrap();
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"tasks": tasks})).await;
    assert_eq!((ack["type"].as_str(), ack["persisted"].as_bool()), (Some("command_ack"), Some(true)), "{ack}");
    assert_eq!(ack["setup"]["tasks"], tasks);
    // a setup change that makes a stored task invalid is rejected as a whole
    // (plain sets max_grasp_height_m 0.05, below grasp_height_m 0.055; valid without the task)
    assert!(GraspSetup::default().patched(&json!({"grasp_height_m": 0.055})).is_ok());
    let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"grasp_height_m": 0.055})).await;
    assert_eq!(reply["code"], "INVALID_COMMAND", "{reply}");
    assert!(reply["message"].as_str().unwrap().starts_with("grasp task plain:"), "{reply}");
    // invalid tasks: bad name, nested tasks, unknown field, unknown task key
    for bad in [json!({"Cup": {}}), json!({"a": {"overrides": {"tasks": {}}}}), json!({"a": {"overrides": {"bogus": 1}}}),
                json!({"a": {"needs": {}}}), json!({"a": {"requires": {"model_kind": "pose"}}})] {
        let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"tasks": bad})).await;
        assert_eq!(reply["code"], "INVALID_COMMAND", "{bad}: {reply}");
    }
    let v_after: Value = reqwest::get(format!("http://{}/api/v1/grasp/setup", w.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(v_after["setup"]["tasks"], tasks, "rejected updates change nothing");
    // the file reloads with the tasks
    let fresh = ArmSupervisor::new(ArmConfig::rebot_dm());
    grasp::load_into(&fresh, &path).await;
    assert_eq!(serde_json::to_value(&fresh.inner().read().await.grasp_setup().unwrap().tasks).unwrap(), tasks);
    // a file whose task does not fit its setup: the task registry is dropped and reported, the
    // other fields stay (fix9 1: one bad key does not reset the whole setup to the profile)
    let base = GraspSetup::default();
    let bad = dir.path().join("bad.json");
    std::fs::write(&bad, json!({"grasp_height_m": 0.055, "tasks": {"plain": {"overrides": {"max_grasp_height_m": 0.05}}}}).to_string()).unwrap();
    let (s, outcome) = grasp::load_setup(&bad, &base);
    assert!(matches!(&outcome, grasp::LoadOutcome::Partial(e, _) if e.contains("dropped [\"tasks\"]")), "{outcome:?}");
    assert_eq!((s.grasp_height_m, s.tasks.len()), (0.055, 0));
    // `{}` deletes all tasks
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"tasks": {}})).await;
    assert_eq!(ack["setup"]["tasks"], json!({}), "{ack}");
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(serde_json::from_str::<Value>(&text).unwrap()["tasks"], json!({}));
}

#[tokio::test]
async fn capabilities_advertise_grasp_tasks() {
    let w = ws_rig(None).await;
    let v: Value = reqwest::get(format!("http://{}/api/v1/observation/schema", w.addr)).await.unwrap().json().await.unwrap();
    assert_eq!((v["capabilities"]["grasp"].as_bool(), v["capabilities"]["grasp_tasks"].as_bool()), (Some(true), Some(true)), "{}", v["capabilities"]);
}

// ---- task models (POST /api/models before the grasp, generation pin) ----

/// A provider that can switch models: `detect` resident (its kind is its name), budget as
/// rebot-vision's defaults (`segment` + `depth` does not fit).
fn switching_models() -> grasp::ProviderModels {
    grasp::ProviderModels {
        generation: 0,
        resident: grasp::ResidentModels { detector: Some("detect".into()), depth: None },
        swap_state: "idle".into(),
        swap_error: None,
        catalogue: [("detect", 8.5), ("segment", 19.5), ("depth", 20.5)].into_iter().map(|(n, mb)| (n.to_string(), Some(mb))).collect(),
        catalogue_kinds: [("detect", "detect"), ("segment", "segment"), ("depth", "depth")].into_iter().map(|(n, k)| (n.to_string(), k.to_string())).collect(),
        catalogue_metric: Default::default(),
        ion: Some([21.5, 62.9, 8.0]),
    }
}

/// [`task_rig`] with tasks that switch models: `seg` (segment, requires it), `segdepth` (segment
/// and depth, over the budget), `nodepth` (unload depth only).
async fn models_rig() -> WsRig {
    let mut w = task_rig(None).await;
    let tasks = json!({
        "seg": {"requires": {"model_kind": "segment"}, "models": {"detector": "segment"}},
        "segdepth": {"models": {"detector": "segment", "depth": "depth"}},
        "nodepth": {"models": {"depth": null}}
    });
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/grasp/setup", json!({"tasks": tasks})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    *w.rig.sim.models.lock().unwrap() = Some(switching_models());
    *w.rig.sim.model_kind.lock().unwrap() = Some("detect".into());
    w
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn task_models_switch_before_the_grasp_once() {
    let mut w = models_rig().await;
    let mut body = tap(&w.rig).await;
    body["task"] = json!("seg");
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let a = heartbeat_until_done(&mut w, ack["action_id"].as_u64().unwrap(), 60.0).await;
    assert_eq!((a["state"].as_str(), a["task"].as_str()), (Some("done"), Some("seg")), "{a}");
    // only the slot the task names; the post-switch reading checked `requires` and was reused
    assert_eq!(*w.rig.sim.set_models_calls.lock().unwrap(), vec![json!({"detector": "segment"})]);
    let m = w.rig.sim.models.lock().unwrap().clone().unwrap();
    assert_eq!((m.generation, m.resident.detector.as_deref()), (1, Some("segment")));
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 2, "one reading before, one after the switch");
    // the resident set already matches: no switch; no swap back after the grasp
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    let a = heartbeat_until_done(&mut w, ack["action_id"].as_u64().unwrap(), 60.0).await;
    assert_eq!(a["state"], "done", "{a}");
    assert_eq!(w.rig.sim.set_models_calls.lock().unwrap().len(), 1);
    assert_eq!(w.rig.sim.mode_info_calls.load(Ordering::SeqCst), 3);
}

#[tokio::test]
async fn task_models_refusals_reject_without_motion() {
    let mut w = models_rig().await;
    let q0 = w.rig.sup.get_observation().await.commanded_positions;
    let mut body = tap(&w.rig).await;
    body["task"] = json!("segdepth");
    let load_failed = grasp::ProviderModels { generation: 1, swap_state: "failed".into(), swap_error: Some("LOAD_FAILED:depth".into()), ..switching_models() };
    let cases = [
        (Some((409, json!({"error": "ION_BUDGET", "need_mb": 69.5, "limit_mb": 62.9}))), Some(switching_models()),
         "task segdepth: model switch refused: ION_BUDGET (need 69.5 MB, limit 62.9 MB)"),
        (Some((409, json!({"error": "SWAP_BUSY"}))), Some(switching_models()), "task segdepth: model switch busy"),
        (Some((400, json!({"error": "no model named \"segment\""}))), Some(switching_models()),
         "task segdepth: model switch refused: no model named \"segment\""),
        (None, None, "task segdepth: provider cannot switch models"),
        // accepted, but the provider's load failed: the poll reads it
        (Some((202, json!({"generation": 1}))), Some(load_failed), "task segdepth: model switch failed: LOAD_FAILED:depth"),
    ];
    for (reply, models, msg) in cases {
        *w.rig.sim.set_models_reply.lock().unwrap() = reply;
        *w.rig.sim.models.lock().unwrap() = models;
        let reply = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
        assert_eq!((reply["type"].as_str(), reply["code"].as_str(), reply["status"].as_u64()), (Some("command_reject"), Some("TASK_UNSUPPORTED"), Some(422)), "{reply}");
        assert_eq!(reply["message"], msg, "{reply}");
    }
    assert_eq!(w.rig.sim.set_models_calls.lock().unwrap().len(), 5);
    let obs = w.rig.sup.get_observation().await;
    assert!(obs.action.is_none(), "no action started: {:?}", obs.action);
    assert_eq!(obs.commanded_positions, q0, "no motion commanded");
    assert!(w.rig.sim.trigger_calls.lock().unwrap().is_empty(), "no detection triggered");
}

/// The control replies (`command_ack` / `command_reject`) received within `within`, keyed by
/// request id.
async fn command_replies(ws: &mut common::TestSocket, ids: &[u64], within: Duration) -> std::collections::HashMap<u64, Value> {
    use futures_util::StreamExt;
    let mut got = std::collections::HashMap::new();
    let _ = tokio::time::timeout(within, async {
        while got.len() < ids.len() {
            let Some(Ok(msg)) = ws.next().await else { return; };
            let Ok(v) = serde_json::from_str::<Value>(&msg.into_text().unwrap()) else { continue; };
            if !matches!(v["type"].as_str(), Some("command_ack" | "command_reject")) { continue; }
            if let Some(id) = v["request_id"].as_u64().filter(|id| ids.contains(id)) { got.insert(id, v); }
        }
    }).await;
    got
}

#[tokio::test]
async fn ws_stop_during_grasp_preflight_cancels_it_at_once() {
    let mut w = models_rig().await;
    let q0 = w.rig.sup.get_observation().await.commanded_positions;
    // the switch is accepted but its generation is never published: the preflight polls 5 s
    *w.rig.sim.set_models_reply.lock().unwrap() = Some((202, json!({"generation": 99})));
    let mut body = tap(&w.rig).await;
    body["task"] = json!("seg");
    let (grasp_id, queued_id, stop_id) = (1_000_000, 1_000_001, 1_000_002);
    let command = |id: u64, path: &str, body: Value| json!({"type":"command", "request_id":id, "generation":w.generation, "epoch_id":w.epoch, "path":path, "body":body});
    common::send(&mut w.ws, command(grasp_id, "/api/v1/action/grasp", body)).await;
    let deadline = Instant::now() + Duration::from_secs(3);
    while w.rig.sim.set_models_calls.lock().unwrap().is_empty() {
        assert!(Instant::now() < deadline, "preflight did not reach the model switch");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    // a motion sent before the stop waits behind the grasp and is cancelled with it
    common::send(&mut w.ws, command(queued_id, "/api/v1/motion/home", json!({}))).await;
    let t = Instant::now();
    common::send(&mut w.ws, command(stop_id, "/api/v1/motion/stop", json!({}))).await;
    let replies = command_replies(&mut w.ws, &[grasp_id, queued_id, stop_id], Duration::from_millis(300)).await;
    let elapsed = t.elapsed();
    assert_eq!(replies.len(), 3, "all three replies within 300 ms: {replies:?}");
    assert!(elapsed < Duration::from_millis(300), "{elapsed:?}");
    assert_eq!(replies[&stop_id]["type"], "command_ack", "{}", replies[&stop_id]);
    for id in [grasp_id, queued_id] {
        let r = &replies[&id];
        assert_eq!((r["type"].as_str(), r["code"].as_str(), r["status"].as_u64()), (Some("command_reject"), Some("STOPPED"), Some(409)), "{r}");
    }
    // past the end of the preflight poll: the grasp never began and nothing moved
    let until = Instant::now() + Duration::from_millis(5600);
    while Instant::now() < until {
        common::send(&mut w.ws, json!({"type":"heartbeat", "generation":w.generation, "epoch_id":w.epoch})).await;
        // telemetry never pauses: read for a fixed 200 ms
        let late = command_replies(&mut w.ws, &[grasp_id, queued_id], Duration::from_millis(200)).await;
        assert!(late.is_empty(), "a second reply arrived: {late:?}");
    }
    let obs = w.rig.sup.get_observation().await;
    assert!(obs.action.is_none() && obs.previous_action.is_none(), "no action started: {:?}", obs.action);
    assert_eq!(obs.commanded_positions, q0, "no motion commanded");
    assert!(w.rig.sim.trigger_calls.lock().unwrap().is_empty(), "no detection triggered");
    // the connection still serves commands
    let ack = common::ws_reply(&mut w.ws, command(stop_id + 1, "/api/v1/motion/stop", json!({})), &["command_ack", "command_reject"]).await;
    assert_eq!((ack["type"].as_str(), ack["request_id"].as_u64()), (Some("command_ack"), Some(stop_id + 1)), "{ack}");
}

#[tokio::test]
async fn task_models_switch_unreachable_fails_as_a_provider_error() {
    let mut w = models_rig().await;
    *w.rig.sim.set_models_reply.lock().unwrap() = Some((503, json!({"error": "busy"})));
    w.rig.sim.models.lock().unwrap().as_mut().unwrap().resident.depth = Some("depth".into());
    let mut body = tap(&w.rig).await;
    body["task"] = json!("nodepth");
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let a = wait_done(&w.rig.sup, ack["action_id"].as_u64().unwrap(), 5.0, |_| {}).await;
    assert_eq!((a.state.as_str(), a.code.as_deref()), ("failed", Some("DETECTION_UNAVAILABLE")), "{a:?}");
    assert!(a.message.as_deref().unwrap().contains("model switch failed: detector returned 503"), "{a:?}");
}

#[tokio::test]
async fn a_frame_from_another_model_generation_fails_the_grasp() {
    let mut w = models_rig().await;
    *w.rig.sim.frame_generation.lock().unwrap() = Some(7);
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", tap(&w.rig).await).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let a = heartbeat_until_done(&mut w, ack["action_id"].as_u64().unwrap(), 20.0).await;
    assert_eq!((a["state"].as_str(), a["code"].as_str(), a["message"].as_str()),
               (Some("failed"), Some("DETECTION_UNAVAILABLE"), Some("model changed during grasp")), "{a}");
    // frames of the generation the grasp started with
    *w.rig.sim.frame_generation.lock().unwrap() = None;
    let ack = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", tap(&w.rig).await).await;
    let a = heartbeat_until_done(&mut w, ack["action_id"].as_u64().unwrap(), 60.0).await;
    assert_eq!(a["state"], "done", "{a}");
}

#[tokio::test]
async fn dry_run_task_models_precedence() {
    let mut w = models_rig().await;
    let mut body = tap(&w.rig).await;
    body["dry_run"] = json!(true);
    let verdict = |res: &Value| (res["task_supported"].as_bool(), res["task_reason"].as_str().map(str::to_string));
    // budget refusal from the catalogue
    body["task"] = json!("segdepth");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(verdict(&res), (Some(false), Some("task segdepth: model switch refused: ION_BUDGET (need 69.5 MB, limit 62.9 MB)".into())), "{res}");
    // a switch that fits: supported, the requirement is not checked on the current set
    body["task"] = json!("seg");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(verdict(&res), (Some(true), Some("needs model switch".into())), "{res}");
    // without the provider's ion budget nothing is computed
    w.rig.sim.models.lock().unwrap().as_mut().unwrap().ion = None;
    body["task"] = json!("segdepth");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body.clone()).await;
    assert_eq!(verdict(&res), (Some(true), Some("needs model switch".into())), "{res}");
    // the resident set matches: the requirement check on the current set
    w.rig.sim.models.lock().unwrap().as_mut().unwrap().resident.detector = Some("segment".into());
    body["task"] = json!("seg");
    let res = common::rpc(&mut w.ws, w.generation, w.epoch, "/api/v1/action/grasp", body).await;
    assert_eq!(verdict(&res), (Some(false), Some("task seg needs model_kind segment, provider has detect".into())), "{res}");
    assert!(w.rig.sim.set_models_calls.lock().unwrap().is_empty(), "dry runs never switch");
    assert!(w.rig.sup.get_observation().await.action.is_none());
}

// ---- depth measurement without motion (`/api/v1/grasp/measure`) ----

fn relative_depth() -> DepthSim {
    DepthSim { metric_model: false, a0: 2.7, b0: 0.45, occluded_table: false, occluded_above_z: None, depth_conf: Some(0.95),
               jaw_clear: Some(true), length_px: Some(60.0), drift_per_frame: false }
}

/// A rig 20 deg off vertical (an oblique table view: the relative fit needs inverse-depth spread),
/// per-request triggers and depth, the server, and a lease held by another connection.
async fn measure_rig(depth: DepthSim) -> WsRig {
    let setup = GraspSetup { camera_tilt_deg: 0.0, ..GraspSetup::default() };
    let r = rig(setup, Truth::same(), 20.0, [0.0, 0.0], true).await;
    r.sim.per_request.store(true, Ordering::SeqCst);
    r.sim.depth_available.store(true, Ordering::SeqCst);
    *r.sim.width_px.lock().unwrap() = Some(40.0);
    *r.sim.depth_sim.lock().unwrap() = Some(depth);
    ws_rig_on(r, None).await
}

async fn post_measure(w: &WsRig, body: Value) -> (u16, Value) {
    let r = reqwest::Client::new().post(format!("http://{}/api/v1/grasp/measure", w.addr)).json(&body).send().await.unwrap();
    (r.status().as_u16(), r.json().await.unwrap())
}

fn cup(v: &Value) -> &Value {
    v["detections"].as_array().unwrap().iter().find(|d| d["label"] == "cup").unwrap_or_else(|| panic!("no cup: {v}"))
}

#[tokio::test]
async fn measure_reports_known_heights_and_the_table_fit_without_moving() {
    let w = measure_rig(relative_depth()).await;
    let q0 = w.rig.sup.inner().read().await.commanded_positions.clone();
    // the whole 0.05 m box, then boxes of a 0.03 m top face
    for (top, height) in [(None, 0.05), (Some(0.03), 0.03)] {
        *w.rig.sim.top.lock().unwrap() = top;
        let (status, v) = post_measure(&w, json!({"label": "CUP"})).await;
        assert_eq!(status, 200, "{v}");
        let fit = &v["table_fit"];
        assert_eq!((fit["ok"].as_bool(), fit["source"].as_str(), fit["metric_model"].as_bool()), (Some(true), Some("oblique_ransac"), Some(false)), "{fit}");
        // the sim's disparity is exactly 1/z = 2.7 disp + 0.45
        assert!((fit["a"].as_f64().unwrap() - 2.7).abs() < 1e-3 && (fit["b"].as_f64().unwrap() - 0.45).abs() < 1e-3, "{fit}");
        assert!(fit["residual"]["rms_mm"].as_f64().unwrap() < 0.1, "{fit}");
        assert_eq!(fit["residual"]["inliers"], fit["n_valid"]);
        assert!(fit["n_valid"].as_u64().unwrap() >= 8 && fit["least_squares"]["r2_inv_z"].as_f64().unwrap() > 0.9999, "{fit}");
        let d = cup(&v);
        assert_eq!(v["detections"].as_array().unwrap().len(), 1, "label filter: {v}");
        let m = &d["measurement"];
        assert!((m["height_m"].as_f64().unwrap() - height).abs() < 0.003, "height {height}: {m}");
        assert_eq!((m["source"].as_str(), m["jaw_clear"].as_bool(), d["why"].is_null()), (Some("oblique_ransac"), Some(true), true), "{d}");
        assert!(m["depth_m"].as_f64().unwrap() > 0.1 && m["width_m"].as_f64().is_some() && m["length_m"].as_f64().is_some(), "{m}");
        assert!(d["disp_fg"].as_f64().unwrap() > d["disp_bg"].as_f64().unwrap());
        // camera pose and calibration identity
        assert_eq!(v["camera"]["pose_source"], "commanded");
        assert_eq!(v["camera"]["commanded_rad"].as_array().unwrap().len(), 6);
        assert_eq!(v["camera"]["lens_known"], true);
        let cal = &v["calibration"];
        assert_eq!((cal["calibrated"].as_bool(), cal["kinematics_corrected"].as_bool(), cal["distortion_modelled"].as_bool()), (Some(false), Some(false), Some(false)), "{cal}");
        assert_eq!(cal["table_z_m"].as_f64(), Some(0.0));
    }
    assert_eq!(w.rig.sim.trigger_calls.lock().unwrap().last().unwrap(), &vec!["yolo".to_string(), "depth".to_string()]);
    let inner = w.rig.sup.inner().read().await;
    assert_eq!(inner.commanded_positions, q0, "nothing moved");
    assert!(inner.active_trajectory.is_none());
}

#[tokio::test]
async fn measure_over_ws_needs_no_lease() {
    let w = measure_rig(relative_depth()).await;
    // a second connection: the lease is held by the rig's controller
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{}/api/v1/ws", w.addr)).await.unwrap();
    let ack = common::ws_reply(&mut ws, json!({"type":"command", "request_id": 1, "path":"/api/v1/grasp/measure", "body":{"pipelines":["depth"]}}), &["command_ack", "command_reject"]).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    assert_eq!(ack["table_fit"]["source"], "oblique_ransac");
    assert!((cup(&ack)["measurement"]["height_m"].as_f64().unwrap() - 0.05).abs() < 0.003, "{ack}");
    assert_eq!(w.rig.sim.trigger_calls.lock().unwrap().last().unwrap(), &vec!["depth".to_string()]);
    // request ids still increase
    let rej = common::ws_reply(&mut ws, json!({"type":"command", "request_id": 1, "path":"/api/v1/grasp/measure", "body":{}}), &["command_ack", "command_reject"]).await;
    assert_eq!(rej["code"], "INVALID_COMMAND", "{rej}");
    let rej = common::ws_reply(&mut ws, json!({"type":"command", "request_id": 2, "path":"/api/v1/grasp/measure", "body":{"pipelines":["yolo"]}}), &["command_ack", "command_reject"]).await;
    assert_eq!((rej["status"].as_u64(), rej["code"].as_str()), (Some(400), Some("INVALID_COMMAND")), "{rej}");
}

#[tokio::test]
async fn measure_metric_model_and_failures_say_why() {
    let w = measure_rig(DepthSim { metric_model: true, a0: 1.0, b0: 0.0, ..relative_depth() }).await;
    let (_, v) = post_measure(&w, json!({})).await;
    assert_eq!((v["table_fit"]["source"].as_str(), v["table_fit"]["b"].as_f64()), (Some("metric_table"), Some(0.0)), "{v}");
    assert!((cup(&v)["measurement"]["height_m"].as_f64().unwrap() - 0.05).abs() < 0.003, "{v}");
    // the person box (score 0.5) is under min_score 0.6
    let (_, v) = post_measure(&w, json!({"min_score": 0.6})).await;
    assert!(v["detections"].as_array().unwrap().iter().all(|d| d["label"] == "cup"), "{v}");
    // table hidden: no fit, the detection says why
    w.rig.sim.depth_sim.lock().unwrap().as_mut().unwrap().occluded_table = true;
    let (status, v) = post_measure(&w, json!({"label": "cup"})).await;
    assert_eq!(status, 200);
    assert_eq!((v["table_fit"]["ok"].as_bool(), v["table_fit"]["why"].as_str(), v["table_fit"]["n_samples"].as_u64()), (Some(false), Some("too_few_samples"), Some(0)), "{v}");
    assert_eq!((cup(&v)["measurement"].is_null(), cup(&v)["why"].as_str()), (true, Some("too_few_samples")));
    // no depth in the frame
    *w.rig.sim.depth_sim.lock().unwrap() = None;
    let (_, v) = post_measure(&w, json!({})).await;
    assert_eq!(v["table_fit"]["why"], "no_depth_frame", "{v}");
    // a provider without per-request pipelines
    w.rig.sim.per_request.store(false, Ordering::SeqCst);
    let (status, v) = post_measure(&w, json!({})).await;
    assert_eq!((status, v["code"].as_str()), (422, Some("UNSUPPORTED")), "{v}");
}

/// The simulated camera, with the commanded positions stepped while the frame is captured.
struct MovingDuringCapture(Arc<SimCamera>);

impl DetectionSource for MovingDuringCapture {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { self.0.inference_enabled() }
    fn set_inference(&self, enabled: bool) -> BoxFuture<'_, Result<(), String>> { self.0.set_inference(enabled) }
    fn next_frame(&self, after: Option<u64>, wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> { self.0.next_frame(after, wait_ms) }
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(true) }) }
    fn trigger(&self, pipelines: &'static [&'static str], wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            {
                let mut inner = self.0.sup.inner().write().await;
                inner.commanded_positions[0] += 0.01;
                inner.target_positions[0] += 0.01;
            }
            self.0.trigger(pipelines, wait_ms).await
        })
    }
}

#[tokio::test]
async fn measure_refuses_a_moving_arm() {
    let w = measure_rig(relative_depth()).await;
    let moving = MovingDuringCapture(w.rig.sim.clone());
    let e = armd::api::rest::ApiError::from(armd::depth_measure::measure(&w.rig.sup, &moving, &json!({})).await.unwrap_err());
    assert_eq!((e.status.as_u16(), e.code.as_deref()), (409, Some("ARM_MOVING")), "{}", e.message);
    // a servo stream running: refused before the trigger
    let calls = w.rig.sim.trigger_calls.lock().unwrap().len();
    {
        let mut inner = w.rig.sup.inner().write().await;
        let q = inner.commanded_positions.clone();
        inner.servo_target = Some(q);
        inner.last_motion_frame = Instant::now();
    }
    let (status, v) = post_measure(&w, json!({})).await;
    assert_eq!((status, v["code"].as_str()), (409, Some("ARM_MOVING")), "{v}");
    assert_eq!(w.rig.sim.trigger_calls.lock().unwrap().len(), calls, "no trigger");
}

#[tokio::test]
async fn capabilities_advertise_grasp_measure() {
    let w = ws_rig(None).await;
    let v: Value = reqwest::get(format!("http://{}/api/v1/observation/schema", w.addr)).await.unwrap().json().await.unwrap();
    assert_eq!(v["capabilities"]["grasp_measure"].as_bool(), Some(true), "{}", v["capabilities"]);
}
