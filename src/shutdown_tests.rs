fn physical(state: EnableState) -> SupervisorInner {
    let mut inner = SupervisorInner::new(ArmConfig::default())
        .with_driver(Box::new(ConfirmedDriver(state)));
    if state == EnableState::Enabled {
        inner.is_torqued = true;
        inner.safety.set_torque(true).unwrap();
    } else if state == EnableState::Disabled {
        inner.torque_intent = armd::TorqueIntent::Off;
    }
    inner
}

#[test]
fn refused_shutdown_latches_stop_until_explicit_recovery_and_rearm() {
    let mut inner = physical(EnableState::Enabled);
    let old_epoch = inner.safety.epoch_id();
    let st = inner.current_admission_stamp();
    inner.check_admission(st).and_then(|a| SupervisorInner::servo(a, vec![0.1; 6], old_epoch)).unwrap();
    assert!(!request_shutdown(&mut inner));
    assert_eq!(inner.safety.state(), &SafetyState::EStop);
    let new_epoch = inner.safety.epoch_id();
    assert_ne!(new_epoch, old_epoch);
    let st = inner.current_admission_stamp();
    assert!(inner.check_admission(st).and_then(|a| SupervisorInner::servo(a, vec![0.1; 6], old_epoch)).is_err());
    let st = inner.current_admission_stamp();
    assert!(inner.check_admission(st).and_then(|a| SupervisorInner::servo(a, vec![0.1; 6], new_epoch)).is_err());
    let st = inner.current_admission_stamp();
    assert!(inner.check_admission(st).and_then(SupervisorInner::enable_torque).is_err());
    inner.clear_fault().unwrap();
    assert_eq!(inner.safety.state(), &SafetyState::Idle);
    let st = inner.current_admission_stamp();
    let ep_now = inner.safety.epoch_id();
    assert!(inner.check_admission(st).and_then(|a| SupervisorInner::servo(a, vec![0.1; 6], ep_now)).is_err());
    let st = inner.current_admission_stamp();
    let adm = inner.check_admission(st).unwrap();
    SupervisorInner::enable_torque(adm).unwrap();
    let st = inner.current_admission_stamp();
    let ep_now = inner.safety.epoch_id();
    assert!(inner.check_admission(st).and_then(|a| SupervisorInner::servo(a, vec![0.1; 6], ep_now)).is_ok());
}

#[test]
fn refused_shutdown_preserves_existing_fault_and_epoch() {
    let mut inner = physical(EnableState::Enabled);
    inner.safety.trigger_fault(FaultReason::ThermalTrip {
        joint_idx: 0,
        temperature: 80.0,
        limit: 70.0,
    });
    let fault = inner.safety.state().clone();
    let epoch = inner.safety.epoch_id();
    assert!(!request_shutdown(&mut inner));
    assert_eq!(inner.safety.state(), &fault);
    assert_eq!(inner.safety.epoch_id(), epoch);
}

#[test]
fn confirmed_disabled_hardware_can_exit_and_cannot_reenable_during_exit() {
    let mut inner = physical(EnableState::Disabled);
    assert!(request_shutdown(&mut inner));
    let st = inner.current_admission_stamp();
    assert!(inner.check_admission(st).and_then(SupervisorInner::enable_torque).is_err());
    let mut unknown = physical(EnableState::Unknown);
    assert!(!request_shutdown(&mut unknown));
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn finalize_shutdown_propagates_refusal_non_zero_and_keeps_torque_off_guarantee() {
    struct AliveGuard(Arc<std::sync::atomic::AtomicBool>);
    impl Drop for AliveGuard {
        fn drop(&mut self) {
            self.0.store(false, Ordering::SeqCst);
        }
    }

    // (a) Executor final commit refused (never confirmed / torqued): must return Err (non-zero
    // exit), log refusal, keep API alive WHILE the owner is handling `CommitShutdown`, AND
    // issue bounded disable through the RT owner before exiting!
    let state = Arc::new(std::sync::Mutex::new(EnableState::Disabled));
    let enable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let disable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv = ToggleableRtDriver {
        state: state.clone(),
        enable_sent: enable_sent.clone(),
        disable_sent: disable_sent.clone(),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;

    let (entered_tx, entered_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let entered_tx = Arc::new(std::sync::Mutex::new(Some(entered_tx)));
    let release_rx = Arc::new(std::sync::Mutex::new(Some(release_rx)));
    let hooks = armd::rt_core::executor::PersistTestHooks {
        on_commit_shutdown: Some(Arc::new(move || {
            if let Some(tx) = entered_tx.lock().unwrap().take() {
                let _ = tx.send(());
            }
            if let Some(rx) = release_rx.lock().unwrap().take() {
                let _ = rx.recv_timeout(Duration::from_secs(5));
            }
        })),
        ..Default::default()
    };
    let handle = sup
        .start_executor_with_hooks(
            armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5)),
            hooks,
        )
        .await
        .unwrap();
    armd::driver::rt_contract::testing::arm_executor(&handle).await;
    let server_alive = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let alive_for_task = server_alive.clone();
    let mut server_handle = tokio::spawn(async move {
        let _guard = AliveGuard(alive_for_task);
        std::future::pending::<std::io::Result<()>>().await
    });

    let sup_f = sup.clone();
    let handle_f = handle.clone();
    let fin_task = tokio::spawn(async move {
        let res = finalize_shutdown(&sup_f, &mut server_handle, Some(handle_f), None).await;
        let _ = server_handle.await;
        res
    });
    // Wait until `armd-control` is actively inside `CommitShutdown` and assert the API
    // server has NOT been aborted while commit is in flight.
    tokio::task::spawn_blocking(move || {
        entered_rx.recv_timeout(Duration::from_secs(2)).expect("CommitShutdown entered");
    })
    .await
    .unwrap();
    tokio::task::yield_now().await;
    assert!(
        server_alive.load(Ordering::SeqCst),
        "API server must stay alive while RT owner is handling CommitShutdown"
    );
    let _ = release_tx.send(());

    let err = fin_task
        .await
        .unwrap()
        .expect_err("refused final shutdown commit must return Err for non-zero exit");
    assert!(
        !server_alive.load(Ordering::SeqCst),
        "API server must be aborted once finalization finishes"
    );
    assert!(
        err.contains("shutdown has not been confirmed") || err.contains("refused"),
        "error must report refusal reason: {err}"
    );
    assert!(handle.is_exited(), "executor must have completed bounded teardown");
    assert!(
        disable_sent.load(Ordering::SeqCst) >= 1,
        "refused final shutdown must still issue torque-off through RT owner"
    );
    assert_eq!(*state.lock().unwrap(), EnableState::Disabled);

    // (b) Confirmed disabled executor: finalize_shutdown commits cleanly and returns Ok(()).
    let state_ok = Arc::new(std::sync::Mutex::new(EnableState::Disabled));
    let drv_ok = ToggleableRtDriver {
        state: state_ok,
        enable_sent: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
        disable_sent: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
    };
    let sup_ok = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_ok)));
    sup_ok.set_lease_enabled(false).await;
    sup_ok.disable_torque().await.unwrap();
    let handle_ok = sup_ok
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    assert!(sup_ok.request_shutdown().await.unwrap());
    let mut server_ok = tokio::spawn(async {
        std::future::pending::<std::io::Result<()>>().await
    });
    finalize_shutdown(&sup_ok, &mut server_ok, Some(handle_ok.clone()), None)
        .await
        .expect("confirmed shutdown must exit cleanly");
    assert!(handle_ok.is_exited());

    // (c) Legacy final shutdown recheck refused (hardware still enabled): returns Err,
    // stops legacy control loop, AND runs bounded legacy disable to keep torque-off guarantee!
    let state_leg = Arc::new(std::sync::Mutex::new(EnableState::Enabled));
    let disable_leg = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv_leg = ToggleableRtDriver {
        state: state_leg.clone(),
        enable_sent: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
        disable_sent: disable_leg.clone(),
    };
    let sup_leg = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv_leg)));
    sup_leg.set_lease_enabled(false).await;
    sup_leg.enable_torque(sup_leg.capture_admission_stamp()).await.unwrap();
    let legacy_stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let mut server_leg = tokio::spawn(async {
        std::future::pending::<std::io::Result<()>>().await
    });
    let err_leg = finalize_shutdown(&sup_leg, &mut server_leg, None, Some(legacy_stop.clone()))
        .await
        .expect_err("refused legacy final shutdown must return Err");
    assert!(err_leg.contains("refused"), "{err_leg}");
    assert!(legacy_stop.load(Ordering::SeqCst));
    assert!(disable_leg.load(Ordering::SeqCst) >= 1);
    assert_eq!(*state_leg.lock().unwrap(), EnableState::Disabled);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_final_shutdown_commit_blocks_concurrent_clear_fault_and_reenable() {
    // Reproduce the legacy post-check race: arm is E-stopped AND disabled when the final
    // check commits shutdown under `inner.write()`, then releases the lock before stopping
    // the server and control loop. Concurrent `clear_fault()` + `set_torque(true)` must be
    // refused while hardware disable remains permitted.
    let state = Arc::new(std::sync::Mutex::new(EnableState::Disabled));
    let enable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let disable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv = ToggleableRtDriver {
        state: state.clone(),
        enable_sent: enable_sent.clone(),
        disable_sent: disable_sent.clone(),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.inner().write().await.torque_intent = armd::TorqueIntent::Off;
    let _ = sup.trigger_e_stop().await;
    assert!(sup.request_shutdown().await.unwrap());

    let legacy_stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let mut server_handle = tokio::spawn(async {
        std::future::pending::<std::io::Result<()>>().await
    });

    let (committed_tx, committed_rx) = tokio::sync::oneshot::channel::<()>();
    let (release_tx, release_rx) = tokio::sync::oneshot::channel::<()>();
    let sup_fin = sup.clone();
    let stop_fin = legacy_stop.clone();
    let fin_task = tokio::spawn(async move {
        finalize_shutdown_with_hook(&sup_fin, &mut server_handle, None, Some(stop_fin), || async move {
            let _ = committed_tx.send(());
            let _ = release_rx.await;
        })
        .await
    });

    // Pause strictly AFTER `inner.commit_shutdown()` dropped `inner.write()` and BEFORE
    // `server_handle.abort()` / `control_stop.store(true)`.
    committed_rx.await.unwrap();
    assert!(!legacy_stop.load(Ordering::SeqCst));

    // Concurrent fault clear and torque enable MUST both be rejected!
    let cf_err = sup
        .clear_fault()
        .await
        .expect_err("clear_fault must be refused once legacy shutdown is committed");
    assert!(cf_err.to_string().contains("shutdown"), "unexpected clear_fault err: {cf_err}");
    let en_err = sup
        .enable_torque(sup.capture_admission_stamp())
        .await
        .expect_err("enable_torque must be refused once legacy shutdown is committed");
    assert!(
        matches!(en_err, armd::supervisor::ArmError::Safety(armd::safety::SafetyError::EStopActive)),
        "unexpected set_torque(true) err: {en_err:?}"
    );
    assert_eq!(
        enable_sent.load(Ordering::SeqCst),
        0,
        "zero torque-enable commands may reach driver after shutdown commit"
    );
    assert_eq!(*state.lock().unwrap(), EnableState::Disabled);

    // Disable access MUST still remain permitted even after shutdown commit.
    let sup_dis = sup.clone();
    let dis_out = tokio::task::spawn_blocking(move || {
        sup_dis.attempt_legacy_panic_disable(Duration::from_millis(200))
    })
    .await
    .unwrap();
    assert_eq!(dis_out, armd::supervisor::PanicDisableOutcome::Confirmed);
    assert!(disable_sent.load(Ordering::SeqCst) >= 1);

    let _ = release_tx.send(());
    fin_task.await.unwrap().expect("committed legacy shutdown exits cleanly");
    assert!(legacy_stop.load(Ordering::SeqCst));
    assert_eq!(enable_sent.load(Ordering::SeqCst), 0);
    assert_eq!(*state.lock().unwrap(), EnableState::Disabled);
}

#[test]
fn rebot_rs_requires_config_while_mock_defaults() {
    let err = resolve_follower_config("rebot-rs", None).unwrap_err();
    assert!(err.contains("rebot-rs"), "error should name follower: {err}");
    assert!(err.contains("--config"), "error should mention --config: {err}");
    assert!(
        err.contains("profiles/rebot_b601_rs.json"),
        "error should include example profile path: {err}"
    );

    let mock = resolve_follower_config("mock", None).unwrap();
    assert_eq!(mock.dof, 6);

    let profile = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/rebot_b601_rs.json");
    let rs = resolve_follower_config("rebot-rs", Some(profile)).unwrap();
    assert_eq!(rs.dof, 6);
    assert!(rs.kinematics.is_some() && rs.workspace.is_some());

    // Pre-transport validation rejects unsupported vendor bindings and conflicts.
    let dir = tempfile::tempdir().unwrap();
    let bad_rs = dir.path().join("bad_rs_mode.json");
    let mut val: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(profile).unwrap()).unwrap();
    val["urdf"] = serde_json::json!(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/ReBot_Arm_RS.urdf"));
    val["control_mode"] = serde_json::json!([
        {"mode": "position"},
        null, null, null, null, null
    ]);
    std::fs::write(&bad_rs, serde_json::to_string_pretty(&val).unwrap()).unwrap();
    let err = resolve_follower_config("rebot-rs", Some(bad_rs.to_str().unwrap())).unwrap_err();
    assert!(err.contains("does not support control mode 'position'"), "{err}");

    // Cross-vendor profile (Feetech profile passed to rebot-rs) fails before transport open.
    let so101 = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    let err = resolve_follower_config("rebot-rs", Some(so101)).unwrap_err();
    assert!(err.contains("conflicts with feetech"), "{err}");

    // Blocker 1 regression: migrated B601-DM profile removing `damiao_gripper` and declaring
    // J7 `position_force` solely via `control_mode` MUST be refused before transport opens
    // in Step 1, because `src/driver.rs` still reads `damiao_gripper` and would otherwise
    // silently run J7 in uncapped legacy POS_VEL.
    let dm_profile = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/profile/rebot-b601dm.json"
    );
    let dm_base: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dm_profile).unwrap()).unwrap();

    let mut migrated_j7 = dm_base.clone();
    migrated_j7.as_object_mut().unwrap().remove("damiao_gripper");
    migrated_j7["control_mode"] = serde_json::json!([
        null, null, null, null, null, null,
        {
            "mode": "position_force",
            "limits": {
                "current_ceiling_raw": 460,
                "close_speed_rad_s": 0.3,
                "calibrated": false
            }
        }
    ]);
    let migrated_j7_path = dir.path().join("migrated_j7_only.json");
    std::fs::write(&migrated_j7_path, serde_json::to_string_pretty(&migrated_j7).unwrap())
        .unwrap();
    let err = resolve_follower_config("rebot-dm", Some(migrated_j7_path.to_str().unwrap()))
        .unwrap_err();
    assert!(err.contains("Step-1 driver path"), "{err}");

    // Matching `damiao_gripper` + explicit `control_mode[6]` passes Step-1 parity check.
    let mut parity_j7 = dm_base.clone();
    parity_j7["control_mode"] = migrated_j7["control_mode"].clone();
    let parity_j7_path = dir.path().join("parity_j7.json");
    std::fs::write(&parity_j7_path, serde_json::to_string_pretty(&parity_j7).unwrap())
        .unwrap();
    let ok_parity =
        resolve_follower_config("rebot-dm", Some(parity_j7_path.to_str().unwrap())).unwrap();
    assert_eq!(ok_parity.dof, 7);

    // Major 1 regression: legacy Damiao profile with omitted `control_mode` and lower
    // commissioned `damiao_ranges[0].v_max = 1.5` remains accepted at daemon startup.
    let mut low_vmax = dm_base.clone();
    low_vmax["damiao_ranges"][0]["v_max"] = serde_json::json!(1.5);
    let low_vmax_path = dir.path().join("legacy_low_vmax.json");
    std::fs::write(&low_vmax_path, serde_json::to_string_pretty(&low_vmax).unwrap()).unwrap();
    let ok_low =
        resolve_follower_config("rebot-dm", Some(low_vmax_path.to_str().unwrap())).unwrap();
    assert_eq!(ok_low.dof, 7);

    // Major 6 regression: Damiao profile without `damiao_ranges` declaring explicit POS_VEL
    // velocity 31.0 (above default wire v_max 30.0) fails identically in `validate()` and startup.
    let mut over_vmax = dm_base;
    over_vmax.as_object_mut().unwrap().remove("damiao_ranges");
    over_vmax.as_object_mut().unwrap().remove("torque_guard");
    over_vmax["control_mode"] = serde_json::json!([
        { "mode": "position_velocity", "limits": { "max_velocity_rad_s": 31.0 } },
        null, null, null, null, null, null
    ]);
    let over_vmax_path = dir.path().join("over_vmax_dm.json");
    std::fs::write(&over_vmax_path, serde_json::to_string_pretty(&over_vmax).unwrap()).unwrap();
    let mut parsed_over = ArmConfig::from_profile_file(&over_vmax_path).unwrap();
    let err_val = parsed_over.validate().unwrap_err();
    let err_start =
        resolve_follower_config("rebot-dm", Some(over_vmax_path.to_str().unwrap())).unwrap_err();
    assert_eq!(err_val, err_start);
    assert!(err_start.contains("exceeds Damiao wire v_max"), "{err_start}");
}

#[test]
fn apply_cli_tool_loads_valid_and_rejects_invalid_tool_json() {
    let dir = tempfile::tempdir().unwrap();
    let valid_path = dir.path().join("tool.json");
    std::fs::write(
        &valid_path,
        r#"{
          "id": "soft_finray_gripper",
          "kind": "gripper",
          "robots": ["b601dm"],
          "tcp_offset": [0.0288, 0.0, 0.0],
          "armd": {
            "extra_check_points_end_m": [[0.032, 0.082, 0.022]],
            "dynamics": {"mass_delta_kg": 0.035, "com_moment_delta_nm": 0.018}
          }
        }"#,
    )
    .unwrap();
    let base = ArmConfig::rebot_dm();
    let applied = apply_cli_tool(base.clone(), Some(valid_path.to_str().unwrap())).unwrap();
    assert_eq!(applied.active_tool.id, "soft_finray_gripper");
    assert_eq!(applied.tcp_offset, [0.0288, 0.0, 0.0]);

    let bad_path = dir.path().join("bad_tool.json");
    std::fs::write(
        &bad_path,
        r#"{"id":"bad","kind":"gripper","robots":["b601dm"],"armd":{"unknown_field":1}}"#,
    )
    .unwrap();
    assert!(apply_cli_tool(base.clone(), Some(bad_path.to_str().unwrap())).is_err());

    // Non-stock tools omitting tcp_offset must be rejected even if tool_xml / tcp_site are declared.
    let missing_tcp_tool = dir.path().join("missing_tcp_tool.json");
    std::fs::write(
        &missing_tcp_tool,
        r#"{"id":"need_tcp","kind":"gripper","robots":["b601dm"],"tool_xml":"absent.xml","tcp_site":"finray_tcp"}"#,
    )
    .unwrap();
    let err_missing_tcp = apply_cli_tool(base.clone(), Some(missing_tcp_tool.to_str().unwrap())).unwrap_err();
    assert!(err_missing_tcp.contains("tcp_offset"), "{err_missing_tcp}");

    // M04 (R3): Reserved `id="default"` with custom tool_xml must be refused.
    let default_spoof_tool = dir.path().join("default_spoof_tool.json");
    std::fs::write(
        &default_spoof_tool,
        r#"{"id":"default","kind":"gripper","tool_xml":"default_spoof.xml"}"#,
    )
    .unwrap();
    let err = apply_cli_tool(base, Some(default_spoof_tool.to_str().unwrap())).unwrap_err();
    assert!(err.contains("default"), "{err}");

    let out = run_tool_info(valid_path.to_str().unwrap(), None).unwrap();
    let parsed: serde_json::Value = serde_json::from_str(&out).unwrap();
    assert_eq!(parsed["ok"], true);
    assert_eq!(parsed["id"], "soft_finray_gripper");
    assert_eq!(parsed["robot_id"], "b601dm");
    assert_eq!(parsed["tcp_offset_m"], serde_json::json!([0.0288, 0.0, 0.0]));

    // B1: Non-UTF-8 ARMD_TOOL path must not be silently swallowed into stock fallback.
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        let base = ArmConfig::rebot_dm();
        let non_utf8_missing = std::ffi::OsStr::from_bytes(b"/nonexistent_\xff/tool.json");
        assert!(apply_cli_tool_with_env(base.clone(), None, Some(non_utf8_missing)).is_err());

        let non_utf8_path = dir.path().join(std::ffi::OsStr::from_bytes(b"tool_\xff.json"));
        std::fs::copy(&valid_path, &non_utf8_path).unwrap();
        let loaded = apply_cli_tool_with_env(base, None, Some(non_utf8_path.as_os_str())).unwrap();
        assert_eq!(loaded.active_tool.id, "soft_finray_gripper");
        assert!(loaded.active_tool.commissioning_required);
    }
}

#[test]
fn cli_owner_flag_and_follower_gate() {
    let dm = ArmConfig::rebot_dm();
    let parsed = parse_cli_args_from(["--follower", "rebot-dm", "--owner", "executor"]).unwrap();
    assert_eq!(parsed.follower.as_deref(), Some("rebot-dm"));
    assert_eq!(parsed.owner.as_deref(), Some("executor"));
    let resolved = armd::rt_core::executor::resolve_startup_owner(
        parsed.owner.as_deref(),
        Some("legacy"),
        Some("legacy"),
        "rebot-dm",
        &dm,
    )
    .unwrap();
    assert_eq!(resolved.effective, armd::rt_core::executor::RtOwner::Executor);
    assert_eq!(resolved.reason, armd::OwnerReason::ExplicitCli);

    // Missing or empty --owner value is rejected.
    assert!(parse_cli_args_from(["--owner"]).is_err());
    assert!(parse_cli_args_from(["--owner", ""]).is_err());

    // Omitted owner defaults to Auto: executor for rebot-dm and mock, legacy for others.
    let default_cli = parse_cli_args_from(["--follower", "rebot-dm"]).unwrap();
    let auto_dm = armd::rt_core::executor::resolve_startup_owner(
        default_cli.owner.as_deref(),
        None,
        None,
        "rebot-dm",
        &dm,
    )
    .unwrap();
    assert_eq!(auto_dm.effective, armd::rt_core::executor::RtOwner::Executor);
    assert_eq!(auto_dm.reason, armd::OwnerReason::AutoQualified);

    let auto_so101 = armd::rt_core::executor::resolve_startup_owner(
        None,
        None,
        None,
        "so-arm101",
        &ArmConfig::default(),
    )
    .unwrap();
    assert_eq!(auto_so101.effective, armd::rt_core::executor::RtOwner::Legacy);
    assert_eq!(auto_so101.reason, armd::OwnerReason::AutoFallbackUnqualifiedFollower);
    assert!(auto_so101.fallback_detail.as_deref().unwrap().contains("so-arm101"));

    // Explicit --owner auto overrides env/config.
    let cli_auto = parse_cli_args_from(["--follower", "rebot-dm", "--owner", "auto"]).unwrap();
    let auto_over_env = armd::rt_core::executor::resolve_startup_owner(
        cli_auto.owner.as_deref(),
        Some("legacy"),
        Some("legacy"),
        "rebot-dm",
        &dm,
    )
    .unwrap();
    assert_eq!(auto_over_env.effective, armd::rt_core::executor::RtOwner::Executor);
    assert_eq!(auto_over_env.reason, armd::OwnerReason::AutoQualified);

    // Unqualified real followers refuse explicit executor with clear error.
    let err = armd::rt_core::executor::validate_startup_owner(
        armd::rt_core::executor::RtOwner::Executor,
        "so-arm101",
    )
    .unwrap_err();
    assert!(err.contains("so-arm101"), "{err}");

    // App config lookup reads arm.armd_owner, falls back to top-level armd_owner, and fails
    // closed on non-string/malformed values (while unrecognized strings are rejected by resolver).
    let dir = tempfile::tempdir().unwrap();
    let cfg_path = dir.path().join("rebot-teleop.config.json");
    std::fs::write(&cfg_path, r#"{"arm":{"armd_owner":"legacy"}}"#).unwrap();
    assert_eq!(read_app_config_armd_owner_from_path(&cfg_path).unwrap().as_deref(), Some("legacy"));
    std::fs::write(&cfg_path, r#"{"armd_owner":"executor","arm":{}}"#).unwrap();
    assert_eq!(read_app_config_armd_owner_from_path(&cfg_path).unwrap().as_deref(), Some("executor"));
    std::fs::write(&cfg_path, r#"{"armd_owner":"executor","arm":{"armd_owner":"auto"}}"#).unwrap();
    assert_eq!(read_app_config_armd_owner_from_path(&cfg_path).unwrap().as_deref(), Some("auto"));
    std::fs::write(&cfg_path, r#"{"arm":{"armd_owner":"legcay"}}"#).unwrap();
    let bad_val = read_app_config_armd_owner_from_path(&cfg_path).unwrap();
    assert_eq!(bad_val.as_deref(), Some("legcay"));
    assert!(armd::rt_core::executor::RequestedRtOwner::resolve(None, None, bad_val.as_deref()).is_err());
    std::fs::write(&cfg_path, r#"{"arm":{"armd_owner":123}}"#).unwrap();
    assert!(read_app_config_armd_owner_from_path(&cfg_path).is_err());
    std::fs::write(&cfg_path, r#"{"arm":"legacy"}"#).unwrap();
    assert!(read_app_config_armd_owner_from_path(&cfg_path).is_err());
    std::fs::write(&cfg_path, r#"["legacy"]"#).unwrap();
    assert!(read_app_config_armd_owner_from_path(&cfg_path).is_err());
    std::fs::write(&cfg_path, r#"{malformed"#).unwrap();
    assert!(read_app_config_armd_owner_from_path(&cfg_path).is_err());

    // Non-UTF-8 ARMD_RT_OWNER fails closed instead of silently falling through to Auto.
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        let non_utf8 = std::ffi::OsStr::from_bytes(b"leg\xffacy");
        let err = read_env_rt_owner_os(Some(non_utf8)).unwrap_err();
        assert!(err.contains("ARMD_RT_OWNER"), "{err}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn real_follower_executor_startup_failure_falls_back_to_legacy_holding_without_torque_off() {
    // Energized real follower (away from rest) where executor init fails recoverably:
    // must fall back to Legacy owner holding with zero torque-off commands sent!
    let state = Arc::new(std::sync::Mutex::new(EnableState::Enabled));
    let enable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let disable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv = ToggleableRtDriver {
        state: state.clone(),
        enable_sent: enable_sent.clone(),
        disable_sent: disable_sent.clone(),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();
    sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();

    let hooks = armd::rt_core::executor::PersistTestHooks {
        fail_init: Some(true),
        ..Default::default()
    };
    let started = start_control_owner_with_hooks(
        &sup,
        "rebot-dm",
        armd::rt_core::executor::RtOwner::Executor,
        Duration::from_millis(10),
        armd::rt_core::sched::RtSchedConfig::default(),
        armd::rt_core::sched::MemoryLock::Skipped("test".into()),
        false,
        false,
        armd::rt_core::executor::PanicPolicy::StopExecutor,
        hooks,
    )
    .await
    .expect("recoverable executor startup failure on rebot-dm must fall back to legacy");

    assert!(started.fell_back_to_legacy);
    assert!(started.executor_handle.is_none());
    let leg_stop = started
        .legacy_control_stop
        .expect("fallback must start a live legacy control loop");
    assert_eq!(sup.owner_mode(), armd::supervisor::OWNER_LEGACY);

    // Wait for at least 3 legacy control ticks to prove the fallback loop is actively holding.
    let wait_deadline = std::time::Instant::now() + Duration::from_secs(2);
    while sup.tick_stats().releases_total < 3 && std::time::Instant::now() < wait_deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    let snap = sup.tick_stats();
    assert_eq!(snap.owner_mode, "legacy");
    assert!(snap.loop_active, "fallback legacy loop must be active: {snap:?}");
    assert!(snap.releases_total >= 3, "fallback legacy loop must advance releases: {snap:?}");
    assert_eq!(
        disable_sent.load(Ordering::SeqCst),
        0,
        "fallback to legacy holding must NEVER send torque-off away from rest"
    );
    assert_eq!(*state.lock().unwrap(), EnableState::Enabled);

    // Clean teardown via deliberate process-exit signal.
    sup.signal_legacy_stop(&leg_stop);
    let _ = sup
        .emergency_process_exit_disable_until(std::time::Instant::now() + Duration::from_millis(500))
        .await;

    // Also verify MIT-configured rebot-dm hands over directly to OWNER_EXECUTOR (Adapter 4)
    // without falling back to legacy or sending any torque-off frames.
    let mut mit_cfg = ArmConfig::rebot_dm();
    if let Some(jt) = mit_cfg.joint_tracking.as_mut() {
        jt.enabled = true;
        jt.joints[0].strategy = armd::model::TrackingStrategy::Mit;
        jt.joints[0].kp = 10.0;
        jt.joints[0].kd = 0.5;
        jt.joints[0].effort_limit_nm = 5.0;
        jt.joints[0].hold_kp = Some(10.0);
        jt.joints[0].hold_kd = Some(0.5);
    }
    let state_mit = Arc::new(std::sync::Mutex::new(EnableState::Disabled));
    let disable_mit = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv_mit = ToggleableRtDriver {
        state: state_mit,
        enable_sent: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
        disable_sent: disable_mit.clone(),
    };
    let sup_mit = Arc::new(ArmSupervisor::new(mit_cfg).with_driver(Box::new(drv_mit)));
    sup_mit.start_dispatcher().unwrap();
    let started_mit = start_control_owner_with_hooks(
        &sup_mit,
        "rebot-dm",
        armd::rt_core::executor::RtOwner::Executor,
        Duration::from_millis(10),
        armd::rt_core::sched::RtSchedConfig::default(),
        armd::rt_core::sched::MemoryLock::Skipped("test".into()),
        false,
        false,
        armd::rt_core::executor::PanicPolicy::StopExecutor,
        armd::rt_core::executor::PersistTestHooks::default(),
    )
    .await
    .expect("MIT-configured rebot-dm must start on executor (Adapter 4)");
    assert!(!started_mit.fell_back_to_legacy);
    assert_eq!(sup_mit.owner_mode(), armd::supervisor::OWNER_EXECUTOR);
    assert_eq!(disable_mit.load(Ordering::SeqCst), 0);
    if let Some(exec_handle) = started_mit.executor_handle {
        let _ = tokio::task::spawn_blocking(move || exec_handle.stop_and_join()).await;
    }

    // Mock follower (no real hardware) still fails fast on executor startup error.
    let sup_mock = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    sup_mock.start_dispatcher().unwrap();
    let mock_err = start_control_owner_with_hooks(
        &sup_mock,
        "mock",
        armd::rt_core::executor::RtOwner::Executor,
        Duration::from_millis(10),
        armd::rt_core::sched::RtSchedConfig::default(),
        armd::rt_core::sched::MemoryLock::Skipped("test".into()),
        false,
        false,
        armd::rt_core::executor::PanicPolicy::StopExecutor,
        armd::rt_core::executor::PersistTestHooks {
            fail_init: Some(true),
            ..Default::default()
        },
    )
    .await
    .err()
    .expect("mock executor startup failure must fail fast");
    assert!(mock_err.contains("Failed to start RT executor"), "{mock_err}");
}

#[cfg(feature = "testing")]
async fn make_dm_for_cli_test(legacy_armed: bool) -> (
    Arc<ArmSupervisor>,
    Arc<std::sync::Mutex<EnableState>>,
    Arc<std::sync::atomic::AtomicUsize>,
) {
    let state = Arc::new(std::sync::Mutex::new(EnableState::Disabled));
    let enable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let disable_sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let drv = ToggleableRtDriver {
        state: state.clone(),
        enable_sent,
        disable_sent: disable_sent.clone(),
    };
    let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
    sup.set_lease_enabled(false).await;
    sup.start_dispatcher().unwrap();
    if legacy_armed {
        sup.enable_torque(sup.capture_admission_stamp()).await.unwrap();
    }
    (sup, state, disable_sent)
}

#[cfg(feature = "testing")]
async fn wait_for_releases(sup: &ArmSupervisor, min: u64) {
    let deadline = std::time::Instant::now() + Duration::from_secs(2);
    while sup.tick_stats().releases_total < min && std::time::Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[cfg(feature = "testing")]
async fn start_dm_for_cli(
    sup: &Arc<ArmSupervisor>,
    cli: &CliArgs,
) -> Result<StartedControlOwner, String> {
    start_control_owner_for_cli(
        sup,
        "rebot-dm",
        armd::rt_core::executor::RtOwner::Executor,
        Duration::from_millis(10),
        armd::rt_core::sched::RtSchedConfig::default(),
        armd::rt_core::sched::MemoryLock::Skipped("test".into()),
        false,
        false,
        armd::rt_core::executor::PanicPolicy::StopExecutor,
        cli,
    )
    .await
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn start_control_owner_for_cli_wires_test_fail_executor_startup_both_ways() {
    // Case 1: without --test-fail-executor-startup -> executor owns and advances releases.
    let cli_off = parse_cli_args_from(["--follower", "rebot-dm", "--owner", "executor"]).unwrap();
    assert!(!cli_off.test_fail_executor_startup);
    let (sup_off, state_off, disable_off) = make_dm_for_cli_test(false).await;
    let started_off = start_dm_for_cli(&sup_off, &cli_off)
        .await
        .expect("rebot-dm without D2 flag must start on executor");
    assert!(!started_off.fell_back_to_legacy);
    assert!(started_off.fallback_error.is_none());
    assert!(started_off.legacy_control_stop.is_none());
    let exec_handle = started_off.executor_handle.expect("executor_handle must be present");
    armd::driver::rt_contract::testing::arm_executor(&exec_handle).await;
    assert_eq!(sup_off.owner_mode(), armd::supervisor::OWNER_EXECUTOR);
    wait_for_releases(&sup_off, 3).await;
    let snap_off = sup_off.tick_stats();
    assert_eq!(snap_off.owner_mode, "executor");
    assert!(snap_off.loop_active, "executor loop must be active: {snap_off:?}");
    assert!(snap_off.releases_total >= 3, "executor must advance releases: {snap_off:?}");
    assert_eq!(disable_off.load(Ordering::SeqCst), 0);
    assert_eq!(*state_off.lock().unwrap(), EnableState::Enabled);
    let _ = tokio::task::spawn_blocking(move || exec_handle.stop_and_join()).await;

    // Case 2: with --test-fail-executor-startup -> simulated spawn failure, handback to legacy
    // holding with StartupFallbackToLegacy, >=3 legacy releases, and 0 torque-off.
    let cli_on = parse_cli_args_from([
        "--follower", "rebot-dm", "--owner", "executor", "--test-fail-executor-startup",
    ])
    .unwrap();
    assert!(cli_on.test_fail_executor_startup);
    let (sup_on, state_on, disable_on) = make_dm_for_cli_test(true).await;
    let started_on = start_dm_for_cli(&sup_on, &cli_on)
        .await
        .expect("with D2 flag on rebot-dm must fall back to legacy");
    assert!(started_on.fell_back_to_legacy);
    assert!(started_on.executor_handle.is_none());
    let err_msg = started_on
        .fallback_error
        .as_deref()
        .expect("fallback_error must record the injected spawn failure");
    assert!(err_msg.contains("simulated armd-control spawn failure"), "unexpected: {err_msg}");
    let leg_stop = started_on.legacy_control_stop.expect("fallback must start legacy loop");
    assert_eq!(sup_on.owner_mode(), armd::supervisor::OWNER_LEGACY);
    assert_eq!(sup_on.owner_reason(), armd::OwnerReason::StartupFallbackToLegacy);
    wait_for_releases(&sup_on, 3).await;
    let snap_on = sup_on.tick_stats();
    assert_eq!(snap_on.owner_mode, "legacy");
    assert!(snap_on.loop_active, "fallback legacy loop must be active: {snap_on:?}");
    assert!(snap_on.releases_total >= 3, "fallback legacy loop must advance releases: {snap_on:?}");
    assert_eq!(disable_on.load(Ordering::SeqCst), 0, "fallback must never send torque-off");
    assert_eq!(*state_on.lock().unwrap(), EnableState::Enabled);
    sup_on.signal_legacy_stop(&leg_stop);
    let _ = sup_on
        .emergency_process_exit_disable_until(std::time::Instant::now() + Duration::from_millis(500))
        .await;
}

#[test]
fn cli_cell_args_parse_and_resolve_precedence() {
    let cli = parse_cli_args_from(["--cell", "cell.json", "--cell-host", "recamera_left"]).unwrap();
    assert_eq!(cli.cell.as_deref(), Some("cell.json"));
    assert_eq!(cli.cell_host.as_deref(), Some("recamera_left"));

    assert!(parse_cli_args_from(["--cell"]).is_err());
    assert!(parse_cli_args_from(["--cell", "   "]).is_err());
    assert!(parse_cli_args_from(["--cell-host"]).is_err());
    assert!(parse_cli_args_from(["--cell-host", "  "]).is_err());

    // Without any cell config, returns Ok(None) (zero overhead default).
    let cfg = ArmConfig::rebot_dm();
    assert!(resolve_cell_context_with_env(&CliArgs::default(), &cfg, None, "mock", None, 8765, None, None)
        .unwrap()
        .is_none());

    // Orphan cell_host without cell path fails closed.
    assert!(resolve_cell_context_with_env(
        &CliArgs {
            cell_host: Some("recamera_left".into()),
            ..Default::default()
        },
        &cfg,
        None,
        "mock",
        None,
        8765,
        None,
        None
    )
    .is_err());
}
