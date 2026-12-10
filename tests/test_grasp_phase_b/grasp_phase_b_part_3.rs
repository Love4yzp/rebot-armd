
// ============================================================================
// 9. Production Axum HTTP + WebSocket E2E on `OWNER_EXECUTOR`
//    (No Pre-Attached Reply Sink, Lease-Free Dry-Run, Live Adaptive WS, Lease-Loss During Plan)
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_executor_ws_end_to_end_live_dry_run_and_lease_loss() {
    use futures_util::StreamExt;
    use tokio::net::TcpListener;
    use tokio_tungstenite::connect_async;

    let (cfg, setup) = fast_mounted_config();
    let gp = cfg.gripper_policy.clone().unwrap();
    let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);
    let q0 = solve_camera_down(&cfg, &setup, [0.42, 0.0, 0.26]);
    let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
    let q7: [f32; 7] = std::array::from_fn(|i| if i < 6 { q0[i] as f32 } else { gp.closed_rad });
    let (drv, _sim) = PhaseBDriver::new(&cfg, &q7, Some(obj_j7), true);
    let cam = CamModel::resolved(&cfg.arm_model, &setup, &cfg.camera_mount, &armd::camera_orientation::CamView::sensor());
    let start_end = cfg.arm_model.fk(&q0);
    let arm_model = cfg.arm_model.clone();

    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(drv)));
    sup.set_lease_enabled(true).await;
    {
        let mut inner = sup.inner().write().await;
        inner.set_grasp_setup(setup.clone());
        inner.commanded_positions = q7.to_vec();
        inner.measured_positions = q7.to_vec();
        inner.target_positions = q7.to_vec();
        let saved = inner.lease_enabled;
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
        inner.lease_enabled = saved;
        for _ in 0..3 {
            inner.tick(0.02);
        }
    }
    // Start RT Executor WITHOUT attaching any external reply sink: production WS routing MUST
    // attach the WS broker reply sink on demand!
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    for _ in 0..100 {
        if sup.hub().latest().is_some_and(|s| !s.rt.owner.boot.is_zero()) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);

    let vision = PhaseBVision::new(sup.clone(), cam.clone(), arm_model, poly.clone(), 0.035, setup.table_z_m);
    let grasp_deps = GraspDeps {
        source: vision.clone(),
        setup_path: None,
    };
    let detector = armd::api::proxy::DetectorUpstream::from_env();
    let diagnostics = armd::diagnostics::DiagnosticsState::global();
    let calibration = armd::calibration::CalibrationDeps::from_env(None, detector.clone());
    let router = armd::api::create_router_calibration_with_auth(
        sup.clone(),
        detector,
        grasp_deps,
        diagnostics,
        calibration,
        armd::OperatorAuth::disabled(),
    );
    // Ephemeral OS port (127.0.0.1:0 — never 18765/18001/18990).
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let srv = tokio::spawn(async move {
        let _ = axum::serve(listener, router).await;
    });

    let http = reqwest::Client::new();
    let req_body = adaptive_request(&cam, &start_end, setup.table_z_m, &poly, 0.035);

    // 9a) Schema advertises both `grasp_select` and `grasp_select_exec` on 6-DOF Executor!
    let schema: Value = http
        .get(format!("http://{addr}/api/v1/observation/schema"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(schema["capabilities"]["grasp_select"], json!(true), "{schema}");
    assert_eq!(schema["capabilities"]["grasp_select_exec"], json!(true), "{schema}");

    // 9b) Lease-free REST dry_run succeeds with 200 OK while NO client holds the lease!
    let mut dry_body = req_body.clone();
    dry_body["dry_run"] = json!(true);
    let rest_dry = http
        .post(format!("http://{addr}/api/v1/action/grasp"))
        .json(&dry_body)
        .send()
        .await
        .unwrap();
    assert_eq!(rest_dry.status(), reqwest::StatusCode::OK);
    let rest_dry_json: Value = rest_dry.json().await.unwrap();
    assert_eq!(rest_dry_json["reachable"], json!(true), "{rest_dry_json}");
    assert_eq!(rest_dry_json["strategy"], json!("adaptive"));
    assert_eq!(rest_dry_json["outcome"], json!("selected"));

    // 9c) REST live grasp (without dry_run: true) refuses with 409 LEASE_REQUIRED.
    let rest_live = http
        .post(format!("http://{addr}/api/v1/action/grasp"))
        .json(&req_body)
        .send()
        .await
        .unwrap();
    assert_eq!(rest_live.status(), reqwest::StatusCode::CONFLICT);
    let rest_live_json: Value = rest_live.json().await.unwrap();
    assert_eq!(rest_live_json["code"], json!("LEASE_REQUIRED"), "{rest_live_json}");

    // 9d) Open WS: lease-free WS dry_run succeeds BEFORE acquiring a lease!
    let (mut ws, _) = connect_async(format!("ws://{addr}/api/v1/ws")).await.unwrap();
    let epoch0 = sup.hub().latest().unwrap().obs.epoch_id;
    let ws_dry = common::ws_reply(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 1,
            "generation": 0,
            "epoch_id": epoch0,
            "path": "/api/v1/action/grasp",
            "body": dry_body
        }),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(ws_dry["type"], json!("command_ack"), "WS lease-free dry_run failed: {ws_dry}");
    assert_eq!(ws_dry["reachable"], json!(true), "{ws_dry}");
    assert_eq!(ws_dry["strategy"], json!("adaptive"));

    // 9e) Acquire WS lease -> test lease loss during planning FIRST (while arm is still at `q0`):
    //     delay preflight 180 ms, release lease mid-flight -> MUST reject with `LEASE_LOST` and
    //     NOT start a macro!
    let granted = common::ws_reply(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "phase_b_ws_e2e"}),
        &["lease_granted", "lease_rejected"],
    )
    .await;
    assert_eq!(granted["type"], json!("lease_granted"), "{granted}");
    let gen0 = granted["generation"].as_u64().unwrap();
    let epoch = sup.hub().latest().unwrap().obs.epoch_id;

    vision.state.lock().unwrap().preflight_delay = Some(Duration::from_millis(180));
    common::send(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 2,
            "generation": gen0,
            "epoch_id": epoch,
            "path": "/api/v1/action/grasp",
            "body": req_body
        }),
    )
    .await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    common::send(&mut ws, json!({"type": "release_lease", "generation": gen0})).await;
    let reject = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if matches!(v["type"].as_str(), Some("command_ack" | "command_reject"))
                && v["request_id"].as_u64() == Some(2)
            {
                return v;
            }
        }
    })
    .await
    .expect("timed out waiting for lease-loss rejection");
    assert_eq!(reject["type"], json!("command_reject"), "{reject}");
    assert_eq!(reject["code"], json!("LEASE_LOST"), "{reject}");
    assert!(
        !sup.hub().latest().unwrap().rt.owner.macro_state.alive,
        "lease loss during planning must NOT start a macro"
    );

    // 9f) Re-acquire WS lease -> live adaptive grasp over WS -> command_ack -> lossless terminal!
    vision.state.lock().unwrap().preflight_delay = None;
    let granted2 = common::ws_reply(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "phase_b_ws_e2e"}),
        &["lease_granted", "lease_rejected"],
    )
    .await;
    assert_eq!(granted2["type"], json!("lease_granted"), "{granted2}");
    let gen = granted2["generation"].as_u64().unwrap();
    let epoch2 = sup.hub().latest().unwrap().obs.epoch_id;

    let live_ack = common::ws_reply(
        &mut ws,
        json!({
            "type": "command",
            "request_id": 3,
            "generation": gen,
            "epoch_id": epoch2,
            "path": "/api/v1/action/grasp",
            "body": req_body
        }),
        &["command_ack", "command_reject"],
    )
    .await;
    assert_eq!(
        live_ack["type"],
        json!("command_ack"),
        "Executor WS live adaptive grasp must be accepted (not 503 EXECUTOR_ROUTING_PENDING): {live_ack}"
    );
    let action_id = live_ack["action_id"].as_u64().expect("action_id on ack");
    assert!(live_ack["expected_duration_s"].as_f64().unwrap_or(0.0) > 0.0);

    // Wait for lossless terminal observation on the WebSocket stream with holding == true!
    let terminal = tokio::time::timeout(Duration::from_secs(20), async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("type").is_none() {
                if let Some(a) = v.get("action").filter(|a| !a.is_null()) {
                    if a["id"].as_u64() == Some(action_id) && a["state"] != "running" {
                        return a.clone();
                    }
                }
            }
        }
    })
    .await
    .expect("timed out waiting for lossless WS adaptive grasp terminal");
    assert_eq!(terminal["state"], json!("done"), "{terminal}");
    assert_eq!(terminal["holding"], json!(true), "{terminal}");
    assert_eq!(
        sup.hub().latest().unwrap().rt.owner.held.map(|h| h.label.as_str().to_string()),
        Some("banana".to_string())
    );

    srv.abort();
    handle.stop_and_join();
}

// ============================================================================
// 10. Verify Companion SDK Doc Request Example Through Actual `armd` Parsers
// ============================================================================

#[test]
fn phase_b_sdk_doc_request_example_parses_cleanly() {
    let doc = include_str!("../../docs/grasp_phase_b_sdk.md");
    let start = doc.find("```json\n").expect("docs/grasp_phase_b_sdk.md must contain a ```json example");
    let rest = &doc[start + "```json\n".len()..];
    let end = rest.find("\n```").expect("closing ``` fence");
    let raw_json = &rest[..end];
    let body: Value = serde_json::from_str(raw_json).expect("valid JSON request example");

    let req = grasp::parse_grasp(&body, &GraspSetup::default()).expect("parse_grasp must accept doc example");
    assert_eq!(req.label, "banana");
    assert_eq!(req.frame_id, Some(7));
    assert_eq!(grasp_select::parse_strategy(&body).unwrap(), Strategy::Adaptive);
    let ev = grasp_select::snapshot::parse_evidence(&body).expect("parse_evidence must accept doc example");
    assert_eq!(ev.contour_norm.as_ref().map(Vec::len), Some(4));
    assert_eq!(ev.height_m, Some([0.032, 0.038]));
    assert_eq!(ev.payload_kg, Some(0.15));
    let prefs = grasp_select::snapshot::parse_preferences(&body).expect("parse_preferences must accept doc example");
    assert_eq!(prefs.approach_side, grasp_select::snapshot::Side::Any);
    assert_eq!(prefs.preferred_max_tilt_deg, Some(45.0));
    assert_eq!(prefs.hard_max_tilt_deg, Some(70.0));
    assert_eq!(grasp_select::snapshot::parse_budget(&body).unwrap(), 500);
}

// ============================================================================
// Shared admission: the same jaw refusal (best_refusal) in dry run and live planning, both
// strategies, both owners
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn shared_admission_refusal_parity_both_strategies_both_owners() {
    let (cfg, setup) = fast_mounted_config();
    let q0 = solve_camera_down(&cfg, &setup, [0.30, 0.0, 0.26]);
    let narrow = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
    for owner in [Owner::Legacy, Owner::Executor] {
        let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, narrow.clone(), 0.035, Some(-1.5), false).await;
        let mut probe = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &narrow, 0.035);
        probe["dry_run"] = json!(true);
        let p = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &probe).await.fields();
        let open = p["evidence"]["jaw_open_width_m"].as_f64().unwrap();
        let he = p["evidence"]["uncertainty"]["hard_error_m"].as_f64().unwrap();
        // the rc7.3 case: reserve -3 mm per side against the +3 mm bound
        let wide = banana([0.30, 0.0], 0.12, 30.0, open - 2.0 * he + 0.006, 90.0);
        let req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &wide, 0.035);
        for strategy in ["adaptive", "legacy"] {
            let mut live = req.clone();
            live["strategy"] = json!(strategy);
            let mut d = live.clone();
            d["dry_run"] = json!(true);
            let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &d).await.fields();
            assert_eq!((dry["reachable"].clone(), dry["code"].clone()), (json!(false), json!("OPENING")), "{strategy}: {dry:?}");
            match rig.plan_adaptive(&live).await.err().expect("live plan refuses") {
                ArmError::Detailed { code, details, .. } => {
                    assert_eq!(code, "OPENING", "{strategy}");
                    for k in ["phase", "code", "value", "bound"] {
                        assert_eq!(details["best_refusal"][k], dry["best_refusal"][k], "{strategy} {k}: {details} vs {dry:?}");
                    }
                    assert_eq!(details["best_refusal"]["bound"], json!(0.003));
                }
                other => panic!("{strategy}: expected a detailed refusal, got {other:?}"),
            }
        }
        rig.shutdown();
    }
}
