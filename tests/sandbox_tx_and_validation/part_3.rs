
#[tokio::test]
async fn sandbox_m5_rejects_expansion_tags_and_enforces_single_and_combined_element_budgets() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // 1. Reject expansion/forbidden XML constructs on both Boundary 1 and Boundary 2
    let expansion_cases = [
        ("replicate", r#"<mujoco><worldbody><replicate count="10"><body name="r"/></replicate></worldbody></mujoco>"#),
        ("frame", r#"<mujoco><worldbody><frame pos="0 0 0"><body name="f"/></frame></worldbody></mujoco>"#),
        ("include", r#"<mujoco><include file="other.xml"/><worldbody/></mujoco>"#),
        ("composite", r#"<mujoco><worldbody><composite type="grid" count="2 2 1"/></worldbody></mujoco>"#),
        ("flexcomp", r#"<mujoco><worldbody><flexcomp name="fx" type="grid" count="2 2 1"/></worldbody></mujoco>"#),
        ("attach", r#"<mujoco><worldbody><attach model="m" body="b"/></worldbody></mujoco>"#),
        ("model", r#"<mujoco><asset><model name="m" file="sub.xml"/></asset><worldbody/></mujoco>"#),
    ];
    for (name, xml) in expansion_cases {
        let id = format!("exp_{name}");
        let (st, body) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": id,
                "scene_json": {"id": id, "name": name, "world_xml": "world.xml"},
                "world_xml": xml
            })),
        )
        .await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "Boundary 1 ({name}): {body}");
        assert_eq!(body["code"], "INVALID_PACK", "Boundary 1 ({name}): {body}");

        let disk_id = format!("disk_exp_{name}");
        write_disk_scene(&tmp.path().join("scenes").join(&disk_id), &disk_id, xml, &[]);
        assert_boundary2_rejected(&state, &app, &disk_id).await;
    }

    // 2. Accept exact MAX_PACK_BODIES and MAX_PACK_GEOMS, reject limit + 1
    let make_bodies_xml = |n: usize| {
        let mut s = String::from("<mujoco><worldbody>");
        for i in 0..n {
            s.push_str(&format!(r#"<body name="b{i}"/>"#));
        }
        s.push_str("</worldbody></mujoco>");
        s
    };
    let make_geoms_xml = |n: usize| {
        let mut s = String::from("<mujoco><worldbody>");
        for i in 0..n {
            s.push_str(&format!(r#"<geom name="g{i}" type="box" size="0.01 0.01 0.01"/>"#));
        }
        s.push_str("</worldbody></mujoco>");
        s
    };

    let (st, ok_bodies) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "exact_bodies",
            "scene_json": {"id": "exact_bodies", "name": "Exact Bodies", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": make_bodies_xml(MAX_PACK_BODIES)
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{ok_bodies}");

    let (st, over_bodies) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "over_bodies",
            "scene_json": {"id": "over_bodies", "name": "Over Bodies", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": make_bodies_xml(MAX_PACK_BODIES + 1)
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{over_bodies}");
    assert_eq!(over_bodies["code"], "INVALID_PACK");

    let (st, ok_geoms) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "exact_geoms",
            "scene_json": {"id": "exact_geoms", "name": "Exact Geoms", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": make_geoms_xml(MAX_PACK_GEOMS)
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{ok_geoms}");

    let (st, over_geoms) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "over_geoms",
            "scene_json": {"id": "over_geoms", "name": "Over Geoms", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": make_geoms_xml(MAX_PACK_GEOMS + 1)
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{over_geoms}");
    assert_eq!(over_geoms["code"], "INVALID_PACK");

    // 3. Combined scene (300 bodies) + tool (250 bodies) = 550 > 512: each uploads fine individually,
    //    but compose_mjcf AND POST /activate reject before compilation!
    let scene_300 = make_bodies_xml(300);
    let tool_250 = make_bodies_xml(250);
    assert_eq!(MAX_XML_ELEMENTS, 4_096);

    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "scene_300_bodies",
            "scene_json": {"id": "scene_300_bodies", "name": "Scene 300", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": scene_300
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, tool_body) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/tools",
        Some(json!({
            "id": "tool_250_bodies",
            "tool_json": {"id": "tool_250_bodies", "name": "Tool 250", "kind": "gripper", "tool_xml": "tool.xml", "robots": ["b601dm"], "tcp_offset": [0.02, 0.0, 0.0]},
            "tool_xml": tool_250
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{tool_body}");

    // Direct compose_mjcf rejects combined overflow
    assert!(compose_mjcf(FALLBACK_BASE_XML, Some(&scene_300), None, Some(&tool_250)).is_err());

    // Activate rejects combined overflow with 400 INVALID_PACK
    let (st, err_act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "scene_300_bodies", "tool": "tool_250_bodies"})),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{err_act}");
    assert_eq!(err_act["code"], "INVALID_PACK", "{err_act}");
}

#[tokio::test]
async fn sandbox_m07_concurrent_warm_bundle_gets_coalesce_stat_walks() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let stl_bytes = valid_asymmetric_stl();
    let world_xml = r#"<mujoco model="warm_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;
    write_disk_scene(
        &tmp.path().join("scenes/warm_scene"),
        "warm_scene",
        world_xml,
        &[("meshes/asym.stl", &stl_bytes)],
    );

    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    state.active.write().await.active_scene = "warm_scene".to_string();
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // Cold GET warms the bundle cache.
    let (st0, body0) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st0, StatusCode::OK, "{body0}");
    assert_eq!(state.bundle_rebuild_count(), 1);
    let expected_sha = body0["composed_xml_sha256"].as_str().unwrap().to_string();

    // Concurrent burst of 12 warm GETs must coalesce onto 1 stat walk and 0 rebuilds.
    state.set_stat_walk_delay_ms(80);
    let walks_before = state.bundle_stat_walk_count();
    let rebuilds_before = state.bundle_rebuild_count();
    let barrier = Arc::new(tokio::sync::Barrier::new(12));
    let mut handles = Vec::new();
    for _ in 0..12 {
        let app_c = app.clone();
        let b_c = barrier.clone();
        handles.push(tokio::spawn(async move {
            b_c.wait().await;
            send_json(&app_c, "GET", "/api/v1/sandbox/bundle", None).await
        }));
    }
    for h in handles {
        let (st, body) = h.await.unwrap();
        assert_eq!(st, StatusCode::OK, "{body}");
        assert_eq!(body["composed_xml_sha256"].as_str(), Some(expected_sha.as_str()));
    }
    assert_eq!(state.bundle_rebuild_count(), rebuilds_before);
    assert_eq!(
        state.bundle_stat_walk_count() - walks_before,
        1,
        "12 concurrent warm GETs must coalesce onto 1 stat walk"
    );

    // Sequential GET after burst must still run a fresh stat check (not stale-cached).
    state.set_stat_walk_delay_ms(0);
    let (st_seq, _) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st_seq, StatusCode::OK);
    assert_eq!(state.bundle_stat_walk_count() - walks_before, 2);
}

#[tokio::test]
async fn sandbox_m08_recover_split_shares_rebuild_semaphore_with_cold_get_bundle() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _upload_guard = UPLOAD_LOCK.lock().await;

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let stl_bytes = valid_asymmetric_stl();
    let world_xml = r#"<mujoco model="split_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;
    write_disk_scene(
        &tmp.path().join("scenes/split_scene"),
        "split_scene",
        world_xml,
        &[("meshes/asym.stl", &stl_bytes)],
    );

    // replay_camera adopts the remote target only when its digests match locally verified
    // packs: read them from a separate state on the same root so this state's cache stays cold.
    let digests = {
        let probe = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        probe.active.write().await.active_scene = "split_scene".to_string();
        let probe_app = app_for(ArmConfig::rebot_dm(), probe);
        let (st, b) = send_json(&probe_app, "GET", "/api/v1/sandbox/bundle", None).await;
        assert_eq!(st, StatusCode::OK, "{b}");
        (b["scene_digest"].clone(), b["tool_digest"].clone())
    };
    let (scene_digest, tool_digest) = digests;
    let (scene_digest_c, tool_digest_c) = (scene_digest.clone(), tool_digest.clone());

    let commit_done = Arc::new(tokio::sync::Notify::new());
    let commit_done_c = commit_done.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/commit",
            post(move || {
                let commit_done_c = commit_done_c.clone();
                let (sd, td) = (scene_digest_c.clone(), tool_digest_c.clone());
                async move {
                    commit_done_c.notify_waiters();
                    (
                        StatusCode::OK,
                        axum::Json(json!({
                            "ok": true,
                            "state": "COMMITTED",
                            "tx_id": "tx-m08",
                            "camera_tx_id": "tx-m08",
                            "robot": "b601dm",
                            "scene": "split_scene",
                            "tool": "default",
                            "scene_digest": sd,
                            "tool_digest": td
                        })),
                    )
                }
            }),
        )
        .route(
            "/sim/state",
            get(move || {
                let (sd, td) = (scene_digest.clone(), tool_digest.clone());
                async move {
                    axum::Json(json!({
                        "tx_id": "tx-m08",
                        "activation_state": "DEGRADED_SPLIT",
                        "robot": "b601dm",
                        "scene": "split_scene",
                        "tool": "default",
                        "scene_digest": sd,
                        "tool_digest": td
                    }))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    state.active.write().await.active_scene = "split_scene".to_string();
    state.set_bundle_rebuild_delay_ms(80);
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let notified = commit_done.notified();
    let app_rec = app.clone();
    let mut rec_handle = tokio::spawn(async move {
        send_json(
            &app_rec,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "replay_camera"})),
        )
        .await
    });

    // Wait until recover_split receives 200 from /sim/scene/commit and enters build_bundle_from_disk,
    // then fire concurrent cold GET /api/v1/sandbox/bundle requests against the empty cache.
    // A recover_split that ends before reaching the commit fails the test instead of hanging it.
    tokio::select! {
        () = notified => {}
        res = &mut rec_handle => panic!("recover-split finished before /sim/scene/commit: {:?}", res.unwrap()),
    }
    tokio::time::sleep(Duration::from_millis(10)).await;
    let mut get_handles = Vec::new();
    for _ in 0..4 {
        let app_get = app.clone();
        get_handles.push(tokio::spawn(async move {
            send_json(&app_get, "GET", "/api/v1/sandbox/bundle", None).await
        }));
    }

    let (st_rec, body_rec) = rec_handle.await.unwrap();
    assert_eq!(st_rec, StatusCode::OK, "{body_rec}");
    assert_eq!(body_rec["state"], "COMMITTED", "{body_rec}");

    for h in get_handles {
        let (st_get, body_get) = h.await.unwrap();
        assert_eq!(st_get, StatusCode::OK, "{body_get}");
        assert!(body_get["composed_xml"].as_str().unwrap().contains("asym.stl"));
    }

    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(
        state.peak_concurrent_rebuilds(),
        1,
        "recover_split and cold GET /bundle must share bundle_rebuild_sem so peak_concurrent_rebuilds == 1"
    );
}

#[tokio::test]
async fn sandbox_bundle_invalidates_cache_on_inplace_same_length_mtime_preserving_overwrite() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let stl_v1 = valid_asymmetric_stl();
    let stl_v2 = make_binary_stl(&[
        (
            [0.0, 0.0, 1.0],
            [[0.0, 0.0, 0.0], [0.09, 0.0, 0.0], [0.0, 0.07, 0.02]],
        ),
        (
            [0.0, -1.0, 0.0],
            [[0.0, 0.0, 0.0], [0.09, 0.0, 0.0], [0.03, 0.0, 0.06]],
        ),
    ]);
    assert_eq!(stl_v1.len(), stl_v2.len());
    assert_ne!(stl_v1, stl_v2);

    let world_xml = r#"<mujoco model="mtime_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;
    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "mtime_scene",
            "scene_json": {"id": "mtime_scene", "name": "Mtime Scene", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": world_xml,
            "assets": {
                "meshes/asym.stl": { "encoding": "base64", "data": b64_encode(&stl_v1) }
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "mtime_scene", "tool": "default"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    // Warm the cache via GET /bundle.
    let (st, bundle) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::OK, "{bundle}");

    // Overwrite meshes/asym.stl IN-PLACE with identical length and restore exact original mtime.
    let target_stl = tmp.path().join("scenes/mtime_scene/meshes/asym.stl");
    let orig_mtime = std::fs::metadata(&target_stl).unwrap().modified().unwrap();
    tokio::time::sleep(Duration::from_millis(5)).await;
    {
        use std::io::Write;
        let mut f = std::fs::OpenOptions::new()
            .write(true)
            .truncate(true)
            .open(&target_stl)
            .unwrap();
        f.write_all(&stl_v2).unwrap();
        f.set_modified(orig_mtime).unwrap();
        f.sync_all().unwrap();
    }
    assert_eq!(
        std::fs::metadata(&target_stl).unwrap().modified().unwrap(),
        orig_mtime
    );

    let (st, err) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "INVALID_PACK", "{err}");
}

#[tokio::test]
async fn sandbox_bundle_cold_rebuild_rejects_mid_build_modification_without_caching() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let stl_v1 = valid_asymmetric_stl();
    let stl_v2 = make_binary_stl(&[
        (
            [0.0, 0.0, 1.0],
            [[0.0, 0.0, 0.0], [0.09, 0.0, 0.0], [0.0, 0.07, 0.02]],
        ),
        (
            [0.0, -1.0, 0.0],
            [[0.0, 0.0, 0.0], [0.09, 0.0, 0.0], [0.03, 0.0, 0.06]],
        ),
    ]);

    let world_xml = r#"<mujoco model="midbuild_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;
    let (st, _) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "midbuild_scene",
            "scene_json": {"id": "midbuild_scene", "name": "Midbuild Scene", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": world_xml,
            "assets": {
                "meshes/asym.stl": { "encoding": "base64", "data": b64_encode(&stl_v1) }
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK);

    state.active.write().await.active_scene = "midbuild_scene".to_string();
    state.set_bundle_rebuild_delay_ms(80);

    let app_get = app.clone();
    let get_handle = tokio::spawn(async move {
        send_json(&app_get, "GET", "/api/v1/sandbox/bundle", None).await
    });

    // Wait until cold build has collected pre_fp and entered its sleep window, then mutate disk.
    tokio::time::sleep(Duration::from_millis(25)).await;
    let target_stl = tmp.path().join("scenes/midbuild_scene/meshes/asym.stl");
    std::fs::write(&target_stl, &stl_v2).unwrap();

    let (st, err) = get_handle.await.unwrap();
    assert!(
        matches!(st, StatusCode::CONFLICT | StatusCode::BAD_REQUEST),
        "unexpected status {st}: {err}"
    );
    assert_eq!(err["code"], "INVALID_PACK", "{err}");

    // Cache must NOT have been populated with a mismatched entry: restoring v1 and re-querying rebuilds cleanly.
    state.set_bundle_rebuild_delay_ms(0);
    std::fs::write(&target_stl, &stl_v1).unwrap();
    let (st2, body2) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st2, StatusCode::OK, "{body2}");
    assert!(body2["composed_xml"].as_str().unwrap().contains("asym.stl"));
}

#[tokio::test]
async fn sandbox_r2_m2_recover_split_rejects_incompatible_remote_tool_for_running_robot() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _up_guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let so101_cfg = armd::tool::baseline_arm_config_for_robot("so101").unwrap();

    for (tool_id, tool_json) in [
        (
            "dm_only_gripper",
            json!({
                "id": "dm_only_gripper",
                "name": "dm_only_gripper",
                "kind": "gripper",
                "robots": ["b601dm"],
                "tcp_offset": [0.02, 0.0, 0.0]
            }),
        ),
        (
            "dm_limits_unrestricted_gripper",
            json!({
                "id": "dm_limits_unrestricted_gripper",
                "name": "dm_limits_unrestricted_gripper",
                "kind": "gripper",
                "robots": [],
                "tcp_offset": [0.02, 0.0, 0.0],
                "armd": {
                    "gripper_policy": {
                        "closed_rad": -2.0
                    }
                }
            }),
        ),
    ] {
        let upload_state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let upload_app = app_for(so101_cfg.clone(), upload_state.clone());
        let (st, up) = send_json(
            &upload_app,
            "POST",
            "/api/v1/sandbox/tools",
            Some(json!({
                "id": tool_id,
                "tool_json": tool_json,
                "tool_xml": "<mujoco><worldbody><body name=\"dm_only_body\"><geom type=\"box\" size=\"0.01 0.01 0.01\"/></body></worldbody></mujoco>"
            })),
        )
        .await;
        assert_eq!(st, StatusCode::OK, "{tool_id}: {up}");
        let remote_td = up["pack_digest"].as_str().unwrap().to_string();

        let td_state = remote_td.clone();
        let tid = tool_id.to_string();
        let td_commit = remote_td.clone();
        let commit_called = Arc::new(Mutex::new(false));
        let commit_c = commit_called.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(move || {
                    let td = td_state.clone();
                    let tname = tid.clone();
                    async move {
                        axum::Json(json!({
                            "tx_id": "split-tx-r2-m2",
                            "activation_state": "DEGRADED_SPLIT",
                            "robot": "so-arm101",
                            "scene": "default",
                            "tool": tname,
                            "scene_digest": Value::Null,
                            "tool_digest": td
                        }))
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let td = td_commit.clone();
                    let commit_c = commit_c.clone();
                    async move {
                        *commit_c.lock().unwrap() = true;
                        axum::Json(json!({
                            "ok": true,
                            "state": "COMMITTED",
                            "tx_id": b["tx_id"],
                            "robot": "so-arm101",
                            "scene_digest": Value::Null,
                            "tool_digest": td
                        }))
                    }
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let rec_state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let rec_app = app_for(so101_cfg.clone(), rec_state.clone());
        let (st_rec, rec) = send_json(
            &rec_app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "replay_camera"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st_rec, StatusCode::CONFLICT, "{tool_id}: {rec}");
        assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{tool_id}: {rec}");
        assert_eq!(rec["state"], "DEGRADED_SPLIT", "{tool_id}: {rec}");
        assert_eq!(rec["tx_id"], "split-tx-r2-m2", "{tool_id}: {rec}");
        assert!(!*commit_called.lock().unwrap(), "{tool_id}: /sim/scene/commit must NOT be called");
        assert!(matches!(
            *rec_state.tx_state.read().await,
            ActivationTxState::DegradedSplit { ref tx_id, target_matches_tx: false, .. } if tx_id.as_deref() == Some("split-tx-r2-m2")
        ));
        let active = rec_state.active.read().await;
        assert_eq!(active.active_tool, "default", "{tool_id} must not be adopted on so-arm101");
        assert!(!active.cached_mjcf.contains("dm_only_body"), "{tool_id} MJCF must not be published");
    }
}

#[tokio::test]
async fn sandbox_r3_m2_unknown_same_tx_target_mismatch_never_commits_local_mjcf() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _up_guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let dm_cfg = ArmConfig::rebot_dm();

    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(dm_cfg, state.clone());

    let (st_a, up_a) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/tools",
        Some(json!({
            "id": "r3_tool_a",
            "tool_json": {
                "id": "r3_tool_a",
                "name": "r3_tool_a",
                "kind": "gripper",
                "robots": ["b601dm"],
                "tcp_offset": [0.02, 0.0, 0.0]
            },
            "tool_xml": "<mujoco><worldbody><body name=\"r3_tool_a_body\"><geom type=\"box\" size=\"0.01 0.01 0.01\"/></body></worldbody></mujoco>"
        })),
    )
    .await;
    assert_eq!(st_a, StatusCode::OK, "{up_a}");

    let (st_b, up_b) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/tools",
        Some(json!({
            "id": "r3_tool_b",
            "tool_json": {
                "id": "r3_tool_b",
                "name": "r3_tool_b",
                "kind": "gripper",
                "robots": ["b601dm"],
                "tcp_offset": [0.03, 0.0, 0.0]
            },
            "tool_xml": "<mujoco><worldbody><body name=\"r3_tool_b_body\"><geom type=\"box\" size=\"0.01 0.01 0.01\"/></body></worldbody></mujoco>"
        })),
    )
    .await;
    assert_eq!(st_b, StatusCode::OK, "{up_b}");
    let tool_b_digest = up_b["pack_digest"].as_str().unwrap().to_string();

    let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let seen_tx_p = seen_tx.clone();
    let seen_tx_s = seen_tx.clone();
    let sim_mode = Arc::new(Mutex::new("COMMITTING"));
    let sim_mode_s = sim_mode.clone();
    let commit_phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let commit_phases_c = commit_phases.clone();
    let td_b_s = tool_b_digest.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let seen_tx_p = seen_tx_p.clone();
                async move {
                    let tx = b["tx_id"].as_str().unwrap().to_string();
                    *seen_tx_p.lock().unwrap() = Some(tx.clone());
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": tx, "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let commit_phases_c = commit_phases_c.clone();
                async move {
                    let phase = b["phase"].as_str().unwrap_or("").to_string();
                    commit_phases_c.lock().unwrap().push(phase);
                    (StatusCode::GATEWAY_TIMEOUT, axum::Json(json!({"error": "commit timeout"})))
                }
            }),
        )
        .route(
            "/sim/state",
            get(move || {
                let seen_tx_s = seen_tx_s.clone();
                let sim_mode_s = sim_mode_s.clone();
                let td_b = td_b_s.clone();
                async move {
                    let tx = seen_tx_s.lock().unwrap().clone().unwrap_or_default();
                    let m = *sim_mode_s.lock().unwrap();
                    if m == "COMMITTING" {
                        axum::Json(json!({
                            "tx_id": tx,
                            "activation_state": "COMMITTING",
                            "robot": "b601dm"
                        }))
                    } else {
                        axum::Json(json!({
                            "tx_id": tx,
                            "activation_state": "DEGRADED_SPLIT",
                            "robot": "b601dm",
                            "scene": "default",
                            "tool": "r3_tool_b",
                            "scene_digest": Value::Null,
                            "tool_digest": td_b
                        }))
                    }
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    // 1. Activate r3_tool_a -> 504 on commit, /sim/state COMMITTING -> Unknown state caching r3_tool_a's MJCF.
    let (st_act, act_err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "default", "tool": "r3_tool_a"})),
    )
    .await;
    assert_eq!(st_act, StatusCode::SERVICE_UNAVAILABLE, "{act_err}");
    assert_eq!(act_err["code"], "SIM_ACTIVATION_UNKNOWN", "{act_err}");
    assert!(matches!(*state.tx_state.read().await, ActivationTxState::Unknown { .. }));

    // 2. Remote /sim/state now reports DEGRADED_SPLIT under the SAME tx_id, but naming r3_tool_b!
    *sim_mode.lock().unwrap() = "DEGRADED_SPLIT";
    let (st_rec, rec) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/recover-split",
        Some(json!({"action": "replay_camera"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st_rec, StatusCode::CONFLICT, "{rec}");
    assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{rec}");
    assert_eq!(rec["state"], "DEGRADED_SPLIT", "{rec}");
    assert!(
        commit_phases.lock().unwrap().as_slice() == ["all"],
        "replay_camera must NOT send camera_only commit on Unknown same-tx tool mismatch: {:?}",
        *commit_phases.lock().unwrap()
    );
    assert!(matches!(
        *state.tx_state.read().await,
        ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
    ));
    let active = state.active.read().await;
    assert_eq!(active.active_tool, "default");
    assert!(!active.cached_mjcf.contains("r3_tool_a_body"));
    assert!(!active.cached_mjcf.contains("r3_tool_b_body"));
}

#[tokio::test]
async fn sandbox_r4_m2_lost_commit_ack_rejects_mismatched_committed_target() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let committed_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let committed_tx_c = committed_tx.clone();

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move {
        loop {
            let Ok((mut sock, _)) = listener.accept().await else {
                break;
            };
            let committed_tx_c = committed_tx_c.clone();
            tokio::spawn(async move {
                let Some((first_line, parsed)) = read_http_request(&mut sock).await else {
                    return;
                };
                if first_line.starts_with("POST /sim/scene/prepare ") {
                    let resp_body = json!({
                        "ok": true,
                        "state": "PREPARED",
                        "tx_id": parsed["tx_id"],
                        "robot": "b601dm"
                    })
                    .to_string();
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        resp_body.len(),
                        resp_body
                    );
                    let _ = sock.write_all(resp.as_bytes()).await;
                } else if first_line.starts_with("POST /sim/scene/commit ") {
                    if let Some(tx) = parsed["tx_id"].as_str() {
                        *committed_tx_c.lock().unwrap() = Some(tx.to_string());
                    }
                    drop(sock);
                } else if first_line.starts_with("GET /sim/state ") {
                    let tx = committed_tx_c.lock().unwrap().clone().unwrap_or_default();
                    // Same tx_id and COMMITTED, but wrong tool reported!
                    let resp_body = json!({
                        "tx_id": tx,
                        "activation_state": "COMMITTED",
                        "robot": "b601dm",
                        "scene": "pcb_suction",
                        "tool": "other_tool"
                    })
                    .to_string();
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        resp_body.len(),
                        resp_body
                    );
                    let _ = sock.write_all(resp.as_bytes()).await;
                }
            });
        }
    });

    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()])
            .with_sim_timeouts(SimTxTimeouts {
                prepare: Duration::from_millis(500),
                commit: Duration::from_millis(500),
                abort: Duration::from_millis(200),
                reconcile: Duration::from_millis(500),
            }),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::CONFLICT, "{err}");
    assert_eq!(err["code"], "SIM_RECOVERY_INCOMPATIBLE", "{err}");
    assert_eq!(state.active.read().await.mode, "none");
    assert_eq!(state.active.read().await.active_scene, "default");
}

#[tokio::test]
async fn sandbox_r4_m3_prepare_degraded_split_requires_explicit_owner_and_matching_target() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for case in ["missing_owner_tx", "same_tx_mismatched_target"] {
        let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let seen_tx_p = seen_tx.clone();
        let commit_called = Arc::new(Mutex::new(false));
        let commit_c = commit_called.clone();
        let case_s = case.to_string();
        let case_p = case.to_string();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let seen_tx_p = seen_tx_p.clone();
                    let case_p = case_p.clone();
                    async move {
                        let tx = b["tx_id"].as_str().unwrap().to_string();
                        *seen_tx_p.lock().unwrap() = Some(tx.clone());
                        if case_p == "missing_owner_tx" {
                            (
                                StatusCode::SERVICE_UNAVAILABLE,
                                axum::Json(json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT"
                                })),
                            )
                        } else {
                            (
                                StatusCode::SERVICE_UNAVAILABLE,
                                axum::Json(json!({
                                    "code": "SIM_ACTIVATION_DEGRADED",
                                    "state": "DEGRADED_SPLIT",
                                    "tx_id": tx,
                                    "scene": "pcb_suction",
                                    "tool": "different_tool"
                                })),
                            )
                        }
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let case_s = case_s.clone();
                    async move {
                        if case_s == "missing_owner_tx" {
                            axum::Json(json!({
                                "activation_state": "DEGRADED_SPLIT",
                                "robot": "b601dm",
                                "scene": "pcb_suction",
                                "tool": "suction"
                            }))
                        } else {
                            axum::Json(json!({"activation_state": "DEGRADED_SPLIT"}))
                        }
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let commit_c = commit_c.clone();
                    async move {
                        *commit_c.lock().unwrap() = true;
                        axum::Json(json!({"ok": true, "state": "COMMITTED"}))
                    }
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{case}: {err}");
        let _ = seen_tx.lock().unwrap().clone().unwrap();
        match state.tx_state.read().await.clone() {
            ActivationTxState::DegradedSplit { tx_id, target_matches_tx, target_composed_mjcf, .. } => {
                assert!(!target_matches_tx, "{case}: target_matches_tx must be false");
                assert!(target_composed_mjcf.is_empty(), "{case}: unverified MJCF must be empty");
                if case == "missing_owner_tx" {
                    assert_eq!(tx_id, None, "unknown remote owner must be stored as None, not fabricated");
                }
            }
            other => panic!("{case}: expected DegradedSplit, got {other:?}"),
        }

        let (st_rec, rec) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "replay_camera"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        if case == "missing_owner_tx" {
            assert_eq!(st_rec, StatusCode::BAD_GATEWAY, "{case}: {rec}");
            assert_eq!(rec["code"], "SIM_STATE_INVALID", "{case}: {rec}");
        } else {
            assert_eq!(st_rec, StatusCode::CONFLICT, "{case}: {rec}");
            assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{case}: {rec}");
        }
        assert!(!*commit_called.lock().unwrap(), "{case}: /sim/scene/commit must NOT be called");
    }
}

#[tokio::test]
async fn sandbox_r4_m4_recovery_rejects_omitted_scene_tool_or_missing_digest() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _up_guard = UPLOAD_LOCK.lock().await;

    // Case 1 (from Idle restart): /sim/state omits `scene`/`tool` -> must NOT fall back to active "default".
    {
        let commit_called = Arc::new(Mutex::new(false));
        let commit_c = commit_called.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(|| async {
                    axum::Json(json!({
                        "tx_id": "restart-missing-target",
                        "activation_state": "DEGRADED_SPLIT",
                        "robot": "b601dm"
                    }))
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move || {
                    let commit_c = commit_c.clone();
                    async move {
                        *commit_c.lock().unwrap() = true;
                        axum::Json(json!({"ok": true, "state": "COMMITTED"}))
                    }
                }),
            );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());
        let (st, rec) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "replay_camera"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::CONFLICT, "{rec}");
        assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{rec}");
        assert!(!*commit_called.lock().unwrap());
    }

    // Case 2 (from Unknown same-tx): digest-bearing uploaded tool where /sim/state omits `tool_digest` -> must NOT match.
    {
        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st_up, up) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/tools",
            Some(json!({
                "id": "r4_m4_tool",
                "tool_json": {
                    "id": "r4_m4_tool",
                    "kind": "gripper",
                    "robots": ["b601dm"],
                    "tcp_offset": [0.02, 0.0, 0.0]
                },
                "tool_xml": "<mujoco><worldbody/></mujoco>"
            })),
        )
        .await;
        assert_eq!(st_up, StatusCode::OK, "{up}");

        let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let seen_tx_p = seen_tx.clone();
        let seen_tx_s = seen_tx.clone();
        let sim_mode = Arc::new(Mutex::new("COMMITTING"));
        let sim_mode_s = sim_mode.clone();
        let commit_phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let commit_phases_c = commit_phases.clone();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let seen_tx_p = seen_tx_p.clone();
                    async move {
                        let tx = b["tx_id"].as_str().unwrap().to_string();
                        *seen_tx_p.lock().unwrap() = Some(tx.clone());
                        axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": tx, "robot": "b601dm"}))
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let commit_phases_c = commit_phases_c.clone();
                    async move {
                        commit_phases_c.lock().unwrap().push(b["phase"].as_str().unwrap_or("").to_string());
                        (StatusCode::GATEWAY_TIMEOUT, axum::Json(json!({"error": "timeout"})))
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let seen_tx_s = seen_tx_s.clone();
                    let sim_mode_s = sim_mode_s.clone();
                    async move {
                        let tx = seen_tx_s.lock().unwrap().clone().unwrap_or_default();
                        if *sim_mode_s.lock().unwrap() == "COMMITTING" {
                            axum::Json(json!({"tx_id": tx, "activation_state": "COMMITTING", "robot": "b601dm"}))
                        } else {
                            // Omitted tool_digest even though local pack has a digest!
                            axum::Json(json!({
                                "tx_id": tx,
                                "activation_state": "DEGRADED_SPLIT",
                                "robot": "b601dm",
                                "scene": "default",
                                "tool": "r4_m4_tool"
                            }))
                        }
                    }
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let (st_act, act_err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "default", "tool": "r4_m4_tool"})),
        )
        .await;
        assert_eq!(st_act, StatusCode::SERVICE_UNAVAILABLE);
        assert_eq!(act_err["code"], "SIM_ACTIVATION_UNKNOWN");

        *sim_mode.lock().unwrap() = "DEGRADED_SPLIT";
        let (st_rec, rec) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/recover-split",
            Some(json!({"action": "replay_camera"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st_rec, StatusCode::CONFLICT, "{rec}");
        assert_eq!(rec["code"], "SIM_SPLIT_RECOVERY_REJECTED", "{rec}");
        assert_eq!(commit_phases.lock().unwrap().as_slice(), &["all".to_string()]);
    }
}

#[tokio::test]
async fn sandbox_r5_m8_commit_degraded_split_without_owner_or_matching_target_never_runs_camera_only() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    for case in ["missing_owner_tx", "mismatched_target"] {
        let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
        let phases_c = phases.clone();
        let case_c = case.to_string();
        let case_s = case.to_string();
        let seen_tx: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let seen_tx_p = seen_tx.clone();
        let seen_tx_s = seen_tx.clone();

        let mock_sim = axum::Router::new()
            .route(
                "/sim/scene/prepare",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let seen_tx_p = seen_tx_p.clone();
                    async move {
                        *seen_tx_p.lock().unwrap() = b["tx_id"].as_str().map(str::to_string);
                        axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                    }
                }),
            )
            .route(
                "/sim/scene/commit",
                post(move |axum::Json(b): axum::Json<Value>| {
                    let phases_c = phases_c.clone();
                    let case_c = case_c.clone();
                    async move {
                        phases_c.lock().unwrap().push(b["phase"].as_str().unwrap_or("").to_string());
                        let body = if case_c == "missing_owner_tx" {
                            json!({"code": "SIM_ACTIVATION_DEGRADED", "state": "DEGRADED_SPLIT"})
                        } else {
                            json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "tx_id": b["tx_id"],
                                "scene": "pcb_suction",
                                "tool": "different_tool"
                            })
                        };
                        (StatusCode::SERVICE_UNAVAILABLE, axum::Json(body))
                    }
                }),
            )
            .route(
                "/sim/state",
                get(move || {
                    let case_s = case_s.clone();
                    let seen_tx_s = seen_tx_s.clone();
                    async move {
                        let tx = seen_tx_s.lock().unwrap().clone().unwrap_or_default();
                        if case_s == "missing_owner_tx" {
                            axum::Json(json!({"activation_state": "DEGRADED_SPLIT"}))
                        } else {
                            axum::Json(json!({
                                "activation_state": "DEGRADED_SPLIT",
                                "tx_id": tx,
                                "scene": "pcb_suction",
                                "tool": "different_tool"
                            }))
                        }
                    }
                }),
            );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let empty_builtins = tempfile::tempdir().unwrap();
        let state = Arc::new(
            SandboxState::new(tmp.path().to_path_buf())
                .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
        );
        let app = app_for(ArmConfig::rebot_dm(), state.clone());

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, StatusCode::SERVICE_UNAVAILABLE, "{case}: {err}");
        assert_eq!(err["code"], "SIM_ACTIVATION_DEGRADED", "{case}: {err}");
        assert_eq!(
            phases.lock().unwrap().as_slice(),
            &["all".to_string()],
            "{case}: camera_only must NOT run without verified owner + matching target"
        );
        assert!(matches!(
            *state.tx_state.read().await,
            ActivationTxState::DegradedSplit { target_matches_tx: false, .. }
        ));
    }
}
