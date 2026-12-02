
// ============================================================================
// 12. M4: Sequences reservation pins replay-step episode IDs against concurrent
//         episode deletion (409 IN_USE while reserved AND after save; both owners)
// ============================================================================

async fn run_sequence_replay_episode_pin_test(owner: RtOwner) {
    let ep_dir = tempfile::tempdir().unwrap();
    let ep_id = "ep_m4_concurrent_pin";
    let ep_id_abort = "ep_m4_abort_unpin";

    let rig = Rig::new(owner, |_| {}).await;
    // Configure EpisodeStore and write two real episodes (catalog + files) BEFORE locking detached inner.
    let seed_episode = |store: &armd::recording::EpisodeStore, id: &str| {
        let sidecar = armd::recording::EpisodeSidecar {
            id: id.into(),
            dataset: "default".into(),
            task: "m4-test".into(),
            source: "sdk".into(),
            sequence_id: None,
            repeat_index: None,
            outcome: "ok".into(),
            recorded_at: "2026-11-24T00:00:00Z".into(),
            duration_s: 0.1,
            frames: 2,
            joint_names: vec![
                "joint_1".into(),
                "joint_2".into(),
                "joint_3".into(),
                "joint_4".into(),
                "joint_5".into(),
                "joint_6".into(),
                "gripper".into(),
            ],
            units: "rad".into(),
            joint_zero: armd::recording::JointZeroStamp::of(&[0.0; 7]),
            profile_id: Some("rebot_b601dm".into()),
            armd_version: "1.6.0".into(),
            fps_nominal: 50.0,
            truncated: false,
            stopped_by: None,
            arm_dof: Some(6),
            gripper_joint: Some(6),
            recovered: None,
            first_state: Some(INSPECT.to_vec()),
            last_state: Some(INSPECT.to_vec()),
            tool_id: None,
            tool_config_digest: None,
            has_gripper_motion: None,
            frames_dropped: None,
        };
        let frames = vec![
            armd::recording::RecordFrame {
                timestamp: 0.0,
                observation_state: INSPECT.to_vec(),
                action: INSPECT.to_vec(),
            },
            armd::recording::RecordFrame {
                timestamp: 0.02,
                observation_state: INSPECT.to_vec(),
                action: INSPECT.to_vec(),
            },
        ];
        store.write_episode(&sidecar, &frames, None).unwrap();
    };

    // Attach the episode store to both supervisor and PublishedConfigHub (shares Arc<Mutex<Catalog>>).
    let store = armd::recording::EpisodeStore::new(Some(ep_dir.path().to_path_buf()));
    seed_episode(&store, ep_id);
    seed_episode(&store, ep_id_abort);
    if owner == RtOwner::Legacy {
        rig.sup.inner().write().await.episodes = store.clone();
    }
    rig.sup.published_config_hub().update(|cfg| {
        cfg.episodes = store.clone();
    });

    let _detached = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    // 12a. Start sequences/save referencing `ep_id`, pause while the reservation is held
    //      (`after_reserve_before_rename`), and attempt a concurrent episode delete -> 409 IN_USE!
    let (at_hook_tx, at_hook_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (go_tx, go_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let go_rx = Arc::new(std::sync::Mutex::new(go_rx));
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        after_reserve_before_rename: Some(Arc::new(move || {
            let _ = at_hook_tx.send(());
            let _ = go_rx.lock().unwrap().recv();
        })),
        ..Default::default()
    });

    let pub0 = rig.sup.published_config().await.unwrap();
    let seq_id = "01J00000000000000000000M41".to_string();
    let seq = armd::sequences::Sequence {
        id: seq_id.clone(),
        name: "seq_m4_replay".into(),
        description: String::new(),
        steps: vec![armd::sequences::Step::Replay {
            episode_id: ep_id.into(),
            speed: 0.5,
            gripper: true,
        }],
        created_at: "2026-11-24T00:00:00Z".into(),
        updated_at: "2026-11-24T00:00:00Z".into(),
        rev: 1,
    };
    let next_seq_file = armd::sequences::SequenceFile {
        sequences: vec![seq.clone()],
    };
    let adm = capture_config_admission(&rig.sup, 601, rig.lease_gen, Some(rig.epoch));
    let prop = build_config_proposal(
        &rig.sup,
        ConfigDomain::Sequences,
        pub0.sequences.revision,
        adm,
        rig.lease_gen,
        pub0.workspace_revision,
    );
    let sup_save = Arc::clone(&rig.sup);
    let seq_path = rig.sequences_path.clone();
    let lease_conn = rig.lease_conn.clone();
    let lease_gen = rig.lease_gen;
    let nf_pub = next_seq_file.clone();
    let save_task = tokio::spawn(async move {
        run_config_commit(
            &sup_save,
            ConfigCommitPlan {
                proposal: prop,
                auth: ConfigAuthContext {
                    admission: adm,
                    lease_holder: Some((HolderLabel::new(&lease_conn), lease_gen)),
                },
                precheck: ReservePrecheck::Sequences {
                    steps: Some(seq.steps.clone()),
                    deleting_sequence_id: None,
                    reserved_pins: Some(armd::sequences::ReservedSequencePins {
                        sequence_id: seq.id.clone(),
                        pose_ids: Vec::new(),
                        episode_ids: vec![ep_id.to_string()],
                    }),
                },
                candidate: ConfigCandidate::Sequences {
                    next_file: next_seq_file.clone(),
                },
                write: ConfigWriteOp::from(Some(PendingWrite::new(
                    seq_path,
                    serde_json::to_string_pretty(&next_seq_file).unwrap(),
                ))),
                expected_workspace_revision: None,
                expected_poses_revision: None,
            },
            || Ok(()),
            move |cfg, act| {
                cfg.sequences.file = nf_pub;
                cfg.sequences.revision = act.revision;
            },
        )
        .await
    });

    // Wait until the Sequences reservation is held and replay episode is pinned.
    tokio::task::spawn_blocking(move || at_hook_rx.recv_timeout(Duration::from_secs(3)).unwrap())
        .await
        .unwrap();

    // Concurrent episode delete while reservation is held MUST fail with 409 IN_USE!
    let del_during = rig
        .sup
        .take_episode_for_delete(ep_id)
        .await
        .expect_err("concurrent episode delete during held Sequences reservation must fail IN_USE");
    assert!(
        matches!(&del_during, ArmError::Detailed { status: 409, code, .. } if code == "IN_USE"),
        "expected 409 IN_USE during held reservation, got {del_during:?}"
    );
    assert!(store.contains(ep_id), "referenced episode must still exist in catalog");

    // Concurrent dataset force-delete MUST ALSO fail with 409 IN_USE while reservation is held!
    let ds_del_during = rig
        .sup
        .take_dataset_episodes_for_delete("default")
        .await
        .expect_err("concurrent dataset force delete must fail IN_USE while reservation is held");
    assert!(
        matches!(&ds_del_during, ArmError::Detailed { status: 409, code, .. } if code == "IN_USE"),
        "expected 409 IN_USE on dataset force delete, got {ds_del_during:?}"
    );
    assert!(store.contains(ep_id) && store.contains(ep_id_abort));

    // Allow the sequence save to complete.
    go_tx.send(()).unwrap();
    let out = save_task
        .await
        .unwrap()
        .expect("sequence save should commit cleanly after refusing concurrent delete");
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    assert_eq!(out.activated.revision, pub0.sequences.revision + 1);

    // 12b. After the save activates, episode delete MUST STILL be refused with 409 IN_USE!
    let del_after = rig
        .sup
        .take_episode_for_delete(ep_id)
        .await
        .expect_err("episode delete after sequence save must fail IN_USE");
    assert!(
        matches!(&del_after, ArmError::Detailed { status: 409, code, .. } if code == "IN_USE"),
        "expected 409 IN_USE after sequence save, got {del_after:?}"
    );
    assert!(store.contains(ep_id));

    // 12c. If a sequence save aborts BEFORE rename (fail_rename_once), its reservation and
    //      episode pin are released Cleared -> episode delete succeeds, and a subsequent save
    //      referencing the deleted episode fails 422 SEQUENCE_REF_MISSING (no dangling ref)!
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        fail_rename_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    });
    let pub1 = rig.sup.published_config().await.unwrap();
    let seq_abort = armd::sequences::Sequence {
        id: "01J00000000000000000000M42".into(),
        name: "seq_m4_abort".into(),
        description: String::new(),
        steps: vec![armd::sequences::Step::Replay {
            episode_id: ep_id_abort.into(),
            speed: 0.5,
            gripper: true,
        }],
        created_at: "2026-11-24T00:00:00Z".into(),
        updated_at: "2026-11-24T00:00:00Z".into(),
        rev: 1,
    };
    let mut abort_file = pub1.sequences.file.clone();
    abort_file.sequences.push(seq_abort.clone());
    let adm2 = capture_config_admission(&rig.sup, 602, rig.lease_gen, Some(rig.epoch));
    let prop2 = build_config_proposal(
        &rig.sup,
        ConfigDomain::Sequences,
        pub1.sequences.revision,
        adm2,
        rig.lease_gen,
        pub1.workspace_revision,
    );
    let abort_err = run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop2,
            auth: ConfigAuthContext {
                admission: adm2,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::Sequences {
                steps: Some(seq_abort.steps.clone()),
                deleting_sequence_id: None,
                reserved_pins: None,
            },
            candidate: ConfigCandidate::Sequences {
                next_file: abort_file.clone(),
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.sequences_path.clone(),
                serde_json::to_string_pretty(&abort_file).unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        |_, _| {},
    )
    .await
    .unwrap_err();
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    assert!(matches!(&abort_err, ArmError::Rejected { status: 500, code, .. } if code == "PERSIST_FAILED"));
    // Pin was released cleanly -> ep_id_abort can now be deleted!
    assert!(rig.sup.take_episode_for_delete(ep_id_abort).await.unwrap());
    assert!(!store.contains(ep_id_abort));

    // Trying to save a sequence referencing the deleted episode fails 422 SEQUENCE_REF_MISSING.
    let adm3 = capture_config_admission(&rig.sup, 603, rig.lease_gen, Some(rig.epoch));
    let prop3 = build_config_proposal(
        &rig.sup,
        ConfigDomain::Sequences,
        pub1.sequences.revision,
        adm3,
        rig.lease_gen,
        pub1.workspace_revision,
    );
    let missing_err = run_config_commit(
        &rig.sup,
        ConfigCommitPlan {
            proposal: prop3,
            auth: ConfigAuthContext {
                admission: adm3,
                lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
            },
            precheck: ReservePrecheck::Sequences {
                steps: Some(seq_abort.steps.clone()),
                deleting_sequence_id: None,
                reserved_pins: None,
            },
            candidate: ConfigCandidate::Sequences {
                next_file: abort_file.clone(),
            },
            write: ConfigWriteOp::from(Some(PendingWrite::new(
                rig.sequences_path.clone(),
                serde_json::to_string_pretty(&abort_file).unwrap(),
            ))),
            expected_workspace_revision: None,
            expected_poses_revision: None,
        },
        || Ok(()),
        |_, _| {},
    )
    .await
    .unwrap_err();
    assert!(
        matches!(&missing_err, ArmError::Detailed { status: 422, code, .. } if code == "SEQUENCE_REF_MISSING"),
        "expected 422 SEQUENCE_REF_MISSING for deleted episode, got {missing_err:?}"
    );
    assert!(!rig.is_config_inhibited().await);

    rig.assert_executor_zero_alloc("M4 sequence replay episode reservation and concurrent delete");
    drop(_detached);
    rig.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sequence_save_reservation_pins_replay_episodes_against_concurrent_delete_legacy() {
    run_sequence_replay_episode_pin_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sequence_save_reservation_pins_replay_episodes_against_concurrent_delete_executor() {
    run_sequence_replay_episode_pin_test(RtOwner::Executor).await;
}

// ============================================================================
// 13. Item 4: Watchdog does NOT start a park during config hold or reconciliation
// ============================================================================

async fn setup_torqued_watchdog_rig(owner: RtOwner, lease_timeout: Duration) -> Rig {
    let dir = tempfile::tempdir().unwrap();
    let keepout_path = dir.path().join("keepout.json");
    let collision_path = dir.path().join("collision.json");
    let gripper_calib_path = dir.path().join("gripper_calib.json");
    let poses_path = dir.path().join("poses.json");
    let sequences_path = dir.path().join("sequences.json");
    let setup_path = dir.path().join("grasp_setup.json");
    let commissioning_path = dir.path().join("tool_commissioning.json");
    let calib_path = dir.path().join("calibration.json");

    let cfg = ArmConfig::rebot_dm();
    assert!(
        cfg.resting_pose.is_some(),
        "test requires default resting_pose so an unblocked watchdog would park"
    );
    let sup = Arc::new(ArmSupervisor::new(cfg));
    armd::keepout::load_into(&sup, &keepout_path).await.unwrap();
    armd::collision::load_into(&sup, &collision_path).await;
    armd::gripper_calib::load_into(&sup, &gripper_calib_path).await;
    armd::poses::load_into(&sup, &poses_path).await;
    armd::sequences::load_into(&sup, &sequences_path).await;
    armd::grasp::load_into(&sup, &setup_path).await;
    armd::tool::load_commissioning_into(&sup, &commissioning_path).await;

    let lease_conn = "rt-c-wd-conn".to_string();
    let closed_conn_id = 7777;
    let (lease_gen, epoch) = {
        let mut inner = sup.inner().write().await;
        inner.lease_timeout = lease_timeout;
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.mark_connection_closed(closed_conn_id);
        let lgen = inner.acquire_lease(&lease_conn).expect("acquire initial lease");
        let adm = inner.current_admission_stamp();
        let admitted = inner.check_admission(adm).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        (lgen, inner.safety.epoch_id())
    };

    if owner == RtOwner::Executor {
        let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(2));
        ecfg.alloc_timing = true;
        let handle = sup.start_executor(ecfg).await.expect("start RT executor");
        let deadline = Instant::now() + Duration::from_secs(3);
        while sup.hub().latest().is_none() {
            assert!(Instant::now() < deadline, "timed out waiting for StateHub snapshot");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(handle.stats().total_allocs(), AllocCounts::ZERO);
    }

    Rig {
        sup,
        _dir: dir,
        keepout_path,
        collision_path,
        gripper_calib_path,
        poses_path,
        sequences_path,
        setup_path,
        commissioning_path,
        calib_path,
        lease_conn,
        lease_gen,
        closed_conn_id,
        epoch,
    }
}

async fn run_watchdog_no_park_during_config_reconciliation_test(owner: RtOwner) {
    // 13a. Keep-out rename + parent-dir fsync failure -> Reconciling + lease expiry on torqued arm
    //      with default `resting_pose` intact -> NO park motion, holds INSPECT, torque stays ON,
    //      observation.watchdog_park_blocked_reason explains why.
    let rig = setup_torqued_watchdog_rig(owner, Duration::from_millis(60)).await;

    let _detached = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };

    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        fail_dir_sync_once: Some(Arc::new(AtomicBool::new(true))),
        ..Default::default()
    });
    let pub0 = rig.sup.published_config().await.unwrap();
    let boxes = vec![KeepoutBox {
        name: "reconcile-wd-box".into(),
        min_m: [0.40, 0.40, 0.40],
        max_m: [0.55, 0.55, 0.55],
    }];
    let (plan, _, _, _) = keepout_plan(&rig, &pub0, boxes, pub0.keepout.revision, 701, rig.lease_gen, false);
    let err = run_config_commit(&rig.sup, plan, || Ok(()), |_, _| {})
        .await
        .unwrap_err();
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    assert!(matches!(&err, ArmError::Rejected { status: 500, code, .. } if code == "PERSIST_FAILED"));
    assert!(rig.keepout_path.exists(), "keep-out file must have been renamed before dir-sync failed");
    assert_eq!(rig.hold_state(ConfigDomain::Keepout).await, Some(HoldState::Reconciling));
    assert!(rig.is_config_inhibited().await);

    // Wait past lease_timeout (60 ms) and drive ticks (Legacy) / read hub (Executor).
    tokio::time::sleep(Duration::from_millis(80)).await;
    let obs = if owner == RtOwner::Legacy {
        let mut last = rig.sup.inner().write().await.tick(0.02);
        for _ in 0..10 {
            last = rig.sup.inner().write().await.tick(0.02);
        }
        last
    } else {
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            if let Some(s) = rig.sup.hub().latest() {
                if matches!(
                    s.obs.safety_state,
                    armd::safety::SafetyState::Fault(armd::safety::FaultReason::WatchdogTimeout)
                ) {
                    break s.obs.clone();
                }
            }
            assert!(Instant::now() < deadline, "timed out waiting for WatchdogTimeout during reconciliation");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    };

    assert!(
        matches!(
            obs.safety_state,
            armd::safety::SafetyState::Fault(armd::safety::FaultReason::WatchdogTimeout)
        ),
        "watchdog must latch WatchdogTimeout without parking, got {:?}",
        obs.safety_state
    );
    assert!(obs.is_torqued, "torque must remain enabled while holding during reconciliation");
    assert_eq!(
        obs.watchdog_park_blocked_reason.as_deref(),
        Some("configuration reconciliation active"),
        "observation must report why watchdog park was blocked"
    );
    assert!(
        obs.action.as_ref().is_none_or(|a| a.kind != "park"),
        "watchdog must NOT start a park action during reconciliation: {:?}",
        obs.action
    );
    for (i, (&p, &exp)) in obs.positions.iter().zip(INSPECT.iter()).enumerate() {
        assert!(
            (p - exp).abs() < 1e-4,
            "joint {i} moved away from INSPECT ({p} vs {exp}) during reconciliation"
        );
    }
    for (i, (&c, &exp)) in obs.commanded_positions.iter().zip(INSPECT.iter()).enumerate() {
        assert!(
            (c - exp).abs() < 1e-4,
            "commanded joint {i} moved away from INSPECT ({c} vs {exp}) during reconciliation"
        );
    }

    // Wait another 80 ms to confirm the arm continues holding position with torque ON.
    tokio::time::sleep(Duration::from_millis(80)).await;
    let obs2 = if owner == RtOwner::Legacy {
        let mut inner = rig.sup.inner().write().await;
        assert!(!inner.pending_normal_unload);
        assert!(inner.watchdog_park.is_none());
        inner.tick(0.02)
    } else {
        rig.sup.hub().latest().unwrap().obs.clone()
    };
    assert!(obs2.is_torqued);
    assert_eq!(
        obs2.watchdog_park_blocked_reason.as_deref(),
        Some("configuration reconciliation active")
    );
    for (i, (&p, &exp)) in obs2.positions.iter().zip(INSPECT.iter()).enumerate() {
        assert!((p - exp).abs() < 1e-4, "joint {i} drifted after hold ({p} vs {exp})");
    }

    rig.assert_executor_zero_alloc("watchdog hold during config reconciliation");
    drop(_detached);
    rig.shutdown().await;

    // 13b. Active pre-rename configuration hold + lease expiry on torqued arm -> NO park motion,
    //      observation reports "configuration hold active".
    let rig_hold = setup_torqued_watchdog_rig(owner, Duration::from_millis(60)).await;
    let _detached_hold = if owner == RtOwner::Executor {
        Some(rig_hold.sup.inner().write().await)
    } else {
        None
    };

    let (at_hook_tx, at_hook_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (go_tx, go_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let go_rx = Arc::new(std::sync::Mutex::new(go_rx));
    rig_hold.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        after_reserve_before_rename: Some(Arc::new(move || {
            let _ = at_hook_tx.send(());
            let _ = go_rx.lock().unwrap().recv();
        })),
        ..Default::default()
    });
    let pub_h = rig_hold.sup.published_config().await.unwrap();
    let boxes_h = vec![KeepoutBox {
        name: "hold-wd-box".into(),
        min_m: [0.40, 0.40, 0.40],
        max_m: [0.55, 0.55, 0.55],
    }];
    let (plan_h, _, _, _) =
        keepout_plan(&rig_hold, &pub_h, boxes_h, pub_h.keepout.revision, 702, rig_hold.lease_gen, false);
    let sup_h = Arc::clone(&rig_hold.sup);
    let commit_task = tokio::spawn(async move {
        run_config_commit(&sup_h, plan_h, || Ok(()), |_, _| {}).await
    });
    tokio::task::spawn_blocking(move || at_hook_rx.recv_timeout(Duration::from_secs(3)).unwrap())
        .await
        .unwrap();

    // Expire lease while the Keepout hold is active (before rename).
    tokio::time::sleep(Duration::from_millis(80)).await;
    let obs_h = if owner == RtOwner::Legacy {
        let mut inner = rig_hold.sup.inner().write().await;
        let o = inner.tick(0.02);
        assert!(!inner.pending_normal_unload && inner.watchdog_park.is_none());
        o
    } else {
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            if let Some(s) = rig_hold.sup.hub().latest() {
                if matches!(
                    s.obs.safety_state,
                    armd::safety::SafetyState::Fault(armd::safety::FaultReason::WatchdogTimeout)
                ) {
                    break s.obs.clone();
                }
            }
            assert!(Instant::now() < deadline, "timed out waiting for WatchdogTimeout during config hold");
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    };
    assert!(obs_h.is_torqued);
    assert_eq!(
        obs_h.watchdog_park_blocked_reason.as_deref(),
        Some("configuration hold active")
    );
    for (i, (&p, &exp)) in obs_h.positions.iter().zip(INSPECT.iter()).enumerate() {
        assert!((p - exp).abs() < 1e-4, "joint {i} moved during config hold ({p} vs {exp})");
    }

    // Release commit hook; commit aborts cleanly before rename (epoch/lease changed on watchdog).
    let _ = go_tx.send(());
    let _ = commit_task.await.unwrap();
    rig_hold.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    rig_hold.assert_executor_zero_alloc("watchdog hold during active config hold");
    drop(_detached_hold);
    rig_hold.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn watchdog_holds_without_parking_during_config_reconciliation_legacy() {
    run_watchdog_no_park_during_config_reconciliation_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn watchdog_holds_without_parking_during_config_reconciliation_executor() {
    run_watchdog_no_park_during_config_reconciliation_test(RtOwner::Executor).await;
}

// ============================================================================
// 14. Round 4 M3 — Public RtExecutorHandle refuses excluded zero setters
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_public_handle_refuses_joint_zero_and_motor_zero_with_executor_unsupported() {
    let rig = Rig::new(RtOwner::Executor, |_| {}).await;
    let handle = rig
        .sup
        .executor_handle()
        .expect("RT executor handle must be present in OWNER_EXECUTOR");

    let pub_before = rig.sup.published_config().await.unwrap();
    let obs_before = rig
        .sup
        .hub()
        .latest()
        .expect("executor published observation")
        .obs
        .clone();
    let dof = pub_before.config.dof;
    assert_eq!(pub_before.joint_zero_offsets.len(), dof);

    // Arm is Idle with torque off — the exact state where the old setters mutated live state.
    let err_sync_jz = handle
        .set_joint_zero_offsets(vec![0.15; dof])
        .expect("maintenance channel healthy")
        .expect_err("public handle set_joint_zero_offsets must fail closed");
    assert!(
        err_sync_jz.contains("EXECUTOR_UNSUPPORTED"),
        "expected EXECUTOR_UNSUPPORTED, got: {err_sync_jz}"
    );

    let err_async_jz = handle
        .set_joint_zero_offsets_async(vec![-0.2; dof])
        .await
        .expect("maintenance channel healthy")
        .expect_err("public handle set_joint_zero_offsets_async must fail closed");
    assert!(
        err_async_jz.contains("EXECUTOR_UNSUPPORTED"),
        "expected EXECUTOR_UNSUPPORTED, got: {err_async_jz}"
    );

    let err_sync_mz = handle
        .set_motor_zero(0)
        .expect("maintenance channel healthy")
        .expect_err("public handle set_motor_zero must fail closed");
    assert!(
        err_sync_mz.contains("EXECUTOR_UNSUPPORTED"),
        "expected EXECUTOR_UNSUPPORTED, got: {err_sync_mz}"
    );

    let err_async_mz = handle
        .set_motor_zero_async(1)
        .await
        .expect("maintenance channel healthy")
        .expect_err("public handle set_motor_zero_async must fail closed");
    assert!(
        err_async_mz.contains("EXECUTOR_UNSUPPORTED"),
        "expected EXECUTOR_UNSUPPORTED, got: {err_async_mz}"
    );

    // Neither live positions/offsets nor PublishedConfig nor disk files changed.
    let pub_after = rig.sup.published_config().await.unwrap();
    let obs_after = rig
        .sup
        .hub()
        .latest()
        .expect("executor published observation")
        .obs
        .clone();
    assert_eq!(pub_after.joint_zero_offsets, pub_before.joint_zero_offsets);
    assert_eq!(pub_after.calibration_revision, pub_before.calibration_revision);
    assert_eq!(pub_after.workspace_revision, pub_before.workspace_revision);
    assert_eq!(obs_after.positions, obs_before.positions);
    assert_eq!(obs_after.commanded_positions, obs_before.commanded_positions);
    assert!(!rig.calib_path.exists(), "calibration.json must not be created");
    assert!(!rig.poses_path.exists(), "poses.json must not be created");

    rig.assert_executor_zero_alloc("public RtExecutorHandle zero refusals");

    // Stopped handle still returns OwnerError::Stopped.
    let stop_handle = handle.clone();
    tokio::task::spawn_blocking(move || stop_handle.stop_and_join())
        .await
        .unwrap();
    assert!(matches!(
        handle.set_joint_zero_offsets(vec![0.0; dof]),
        Err(armd::rt_core::executor::OwnerError::Stopped)
    ));
    assert!(matches!(
        handle.set_motor_zero(0),
        Err(armd::rt_core::executor::OwnerError::Stopped)
    ));
    let _ = rig;
}

// ============================================================================
// 15. Round 4 M2 — Legacy zero shares config reservation with staged pose writes
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn legacy_zero_and_staged_pose_write_are_mutually_exclusive_and_stale_marks_survive_restart() {
    let rig = Rig::new(RtOwner::Legacy, |_| {}).await;
    let det_up = armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap();
    let mut deps = CalibrationDeps::new(rig.calib_path.clone(), Some(rig.setup_path.clone()), det_up);
    deps.backup_dir = rig._dir.path().join("backups");

    // Move J2 away from reference (0.0) by 0.12 rad (> STALE_THRESHOLD_RAD = 0.5 deg), torque off.
    {
        let mut inner = rig.sup.inner().write().await;
        inner.is_torqued = false;
        let mut q = inner.config.home_positions.clone();
        q[1] += 0.12;
        inner.measured_positions = q.clone();
        inner.commanded_positions = q.clone();
        inner.target_positions = q;
    }

    let make_pose = |pub_cfg: &armd::rt_core::requests::config::PublishedConfig, name: &str| NamedPose {
        id: armd::recording::new_ulid(),
        name: name.into(),
        positions: INSPECT.to_vec(),
        tcp: pub_cfg.pose_tcp(&INSPECT),
        saved_at_ms: 1000,
        profile_id: pub_cfg.config.profile_id.clone(),
        arm_dof: Some(pub_cfg.config.arm_dof()),
        gripper_joint: pub_cfg.config.gripper_index(),
        joint_names: Some(pub_cfg.joint_names()),
        tool_id: Some(pub_cfg.config.active_tool.id.clone()),
        tool_config_digest: Some(pub_cfg.config.active_tool.config_digest.clone()),
        stale: None,
    };

    let build_pose_plan =
        |rig: &Rig, pub_cfg: &armd::rt_core::requests::config::PublishedConfig, poses: Vec<NamedPose>| {
            let next_list = PoseList {
                profile_id: pub_cfg.config.profile_id.clone(),
                arm_dof: Some(pub_cfg.config.arm_dof()),
                gripper_joint: pub_cfg.config.gripper_index(),
                joint_names: Some(pub_cfg.joint_names()),
                poses,
            };
            let adm = capture_config_admission(&rig.sup, 10, rig.lease_gen, Some(rig.epoch));
            let prop = build_config_proposal(
                &rig.sup,
                ConfigDomain::Poses,
                pub_cfg.poses.revision,
                adm,
                rig.lease_gen,
                pub_cfg.workspace_revision,
            );
            let nl_pub = next_list.clone();
            let plan = ConfigCommitPlan {
                proposal: prop,
                auth: ConfigAuthContext {
                    admission: adm,
                    lease_holder: Some((HolderLabel::new(&rig.lease_conn), rig.lease_gen)),
                },
                precheck: ReservePrecheck::PosesSave,
                candidate: ConfigCandidate::Poses {
                    next_list: next_list.clone(),
                },
                write: ConfigWriteOp::from(Some(PendingWrite::new(
                    rig.poses_path.clone(),
                    serde_json::to_string_pretty(&next_list).unwrap(),
                ))),
                expected_workspace_revision: None,
                expected_poses_revision: None,
            };
            (plan, nl_pub)
        };

    // Seed initial pose "p_initial" through the common commit path.
    let pub0 = rig.sup.published_config().await.unwrap();
    let p_initial = make_pose(&pub0, "p_initial");
    let (plan0, nl0) = build_pose_plan(&rig, &pub0, vec![p_initial.clone()]);
    run_config_commit(&rig.sup, plan0, || Ok(()), move |cfg, act| {
        cfg.poses.list = nl0;
        cfg.poses.revision = act.revision;
    })
    .await
    .expect("initial pose save");

    // Part A (review interleaving): staged pose write holds reservation, paused after Reserve
    // and staging, strictly before VerifyAuthority + rename_only().
    let (at_hook_tx, at_hook_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let (go_tx, go_rx) = std::sync::mpsc::sync_channel::<()>(1);
    let go_rx = Arc::new(std::sync::Mutex::new(go_rx));
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        after_reserve_before_rename: Some(Arc::new(move || {
            let _ = at_hook_tx.send(());
            let _ = go_rx.lock().unwrap().recv();
        })),
        ..Default::default()
    });

    let pub1 = rig.sup.published_config().await.unwrap();
    let p_staged = make_pose(&pub1, "p_staged");
    let (plan1, nl1) = build_pose_plan(&rig, &pub1, vec![p_initial.clone(), p_staged.clone()]);
    let sup1 = Arc::clone(&rig.sup);
    let pose_save_task = tokio::spawn(async move {
        run_config_commit(&sup1, plan1, || Ok(()), move |cfg, act| {
            cfg.poses.list = nl1;
            cfg.poses.revision = act.revision;
        })
        .await
    });

    // Wait until poses/save holds the reservation and has staged poses.json.
    tokio::task::spawn_blocking(move || at_hook_rx.recv_timeout(Duration::from_secs(3)).unwrap())
        .await
        .unwrap();

    // While poses/save holds the reservation, legacy zero check/run/restore MUST refuse CONFIG_BUSY
    // without touching offsets, positions, or files.
    let offsets_before = rig.sup.inner().read().await.joint_zero_offsets.clone();
    {
        let inner = rig.sup.inner().read().await;
        let check_err = armd::motor_zero::check(&inner, &json!({"joints": [2], "method": "software"}))
            .expect_err("motor_zero::check must refuse while Poses reservation is held");
        assert_eq!(check_err.status, 409);
        assert_eq!(check_err.code, "CONFIG_BUSY");

        let restore_check_err = armd::motor_zero::check_restore(&inner, &json!({"backup": "b1"}))
            .expect_err("motor_zero::check_restore must refuse while Poses reservation is held");
        assert_eq!(restore_check_err.status, 409);
        assert_eq!(restore_check_err.code, "CONFIG_BUSY");

        let calib_err = armd::calibration::begin_checks(&inner)
            .expect_err("calibration::begin_checks must refuse while Poses reservation is held");
        assert_eq!(calib_err.status, 409);
        assert_eq!(calib_err.code, "CONFIG_BUSY");
    }

    let ok_lease: armd::calibration::LeaseCheck = Box::new(|_| Ok(()));
    let sw_req = armd::motor_zero::MotorZeroRequest {
        joints: vec![1],
        dry_run: false,
        force: true,
        method: Some("software".into()),
    };
    let sw_err = armd::motor_zero::run(&rig.sup, &deps, sw_req.clone(), &ok_lease)
        .await
        .expect_err("software motor_zero::run must refuse CONFIG_BUSY while Poses reservation is held");
    assert_eq!(sw_err.status, 409);
    assert_eq!(sw_err.code, "CONFIG_BUSY");

    let hw_req = armd::motor_zero::MotorZeroRequest {
        joints: vec![1],
        dry_run: false,
        force: true,
        method: Some("motor".into()),
    };
    let hw_err = armd::motor_zero::run(&rig.sup, &deps, hw_req, &ok_lease)
        .await
        .expect_err("hard motor_zero::run must refuse CONFIG_BUSY while Poses reservation is held");
    assert_eq!(hw_err.status, 409);
    assert_eq!(hw_err.code, "CONFIG_BUSY");
    assert_eq!(rig.sup.inner().read().await.joint_zero_offsets, offsets_before);
    assert!(!rig.calib_path.exists(), "refused zero must not write calibration.json");

    // Unpause staged pose write -> succeeds cleanly with both poses saved.
    let _ = go_tx.send(());
    pose_save_task
        .await
        .unwrap()
        .expect("staged pose save completes after refused zero");
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());

    // Part B (reverse interleaving): legacy software zero starts FIRST (holding the shared
    // ConfigHold across capture + apply + invalidate_after_zero) while a pre-zero staged pose
    // write races it concurrently -> pose write MUST be refused and NEVER overwrite stale marks!
    let pub_pre_zero = rig.sup.published_config().await.unwrap();
    let p_raced = make_pose(&pub_pre_zero, "p_raced");
    let (plan_raced, nl_raced) = build_pose_plan(
        &rig,
        &pub_pre_zero,
        vec![p_initial.clone(), p_staged.clone(), p_raced.clone()],
    );
    let (plan_post_zero, nl_post_zero) = build_pose_plan(
        &rig,
        &pub_pre_zero,
        vec![p_initial.clone(), p_staged.clone(), p_raced],
    );

    let sup_z = Arc::clone(&rig.sup);
    let deps_z = deps.clone();
    let zero_task = tokio::spawn(async move {
        let lease_ok: armd::calibration::LeaseCheck = Box::new(|_| Ok(()));
        armd::motor_zero::run(&sup_z, &deps_z, sw_req, &lease_ok).await
    });

    // Wait until legacy zero has acquired the shared ConfigHold reservation.
    let wait_deadline = Instant::now() + Duration::from_secs(3);
    loop {
        if rig.sup.inner().read().await.core.config().held().is_some() {
            break;
        }
        assert!(Instant::now() < wait_deadline, "legacy zero did not acquire ConfigHold");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Attempt concurrent staged pose write while legacy zero holds the reservation -> REFUSED.
    let raced_err = run_config_commit(&rig.sup, plan_raced, || Ok(()), move |cfg, act| {
        cfg.poses.list = nl_raced;
        cfg.poses.revision = act.revision;
    })
    .await
    .expect_err("staged pose write must be refused while legacy zero holds ConfigHold");
    assert!(
        matches!(
            &raced_err,
            ArmError::Rejected { status: 409, code, .. }
                if code == "CONFIG_BUSY" || code == "POLICY_REVISION_MISMATCH"
        ) || matches!(&raced_err, ArmError::PolicyRevisionMismatch { .. }),
        "expected 409 CONFIG_BUSY or POLICY_REVISION_MISMATCH, got {raced_err:?}"
    );

    // Legacy zero completes cleanly and releases the reservation.
    let zero_out = zero_task.await.unwrap().expect("legacy software zero succeeds");
    assert_eq!(zero_out["zero_method"], json!("software"));
    assert!(
        rig.sup.inner().read().await.core.config().held().is_none(),
        "ConfigHold must be released once legacy zero finishes"
    );

    // A stale pre-zero pose write dispatched after zero finishes MUST also fail revision check.
    let post_err = run_config_commit(&rig.sup, plan_post_zero, || Ok(()), move |cfg, act| {
        cfg.poses.list = nl_post_zero;
        cfg.poses.revision = act.revision;
    })
    .await
    .expect_err("stale pre-zero pose write must not overwrite stale marks after zero");
    assert!(
        matches!(&post_err, ArmError::PolicyRevisionMismatch { .. })
            || matches!(&post_err, ArmError::Rejected { status: 409, code, .. } if code == "POLICY_REVISION_MISMATCH"),
        "expected POLICY_REVISION_MISMATCH after zero, got {post_err:?}"
    );

    // Simulate a daemon restart (`poses::load_into`, poses.rs:633): stale marks MUST survive!
    let restarted = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    armd::poses::load_into(&restarted, &rig.poses_path).await;
    let reloaded = restarted.inner().read().await.poses.list.poses.clone();
    assert_eq!(
        reloaded.len(),
        2,
        "only pre-zero poses should exist after refused raced save: {reloaded:?}"
    );
    for name in ["p_initial", "p_staged"] {
        let p = reloaded
            .iter()
            .find(|p| p.name == name)
            .unwrap_or_else(|| panic!("missing pose '{name}' after restart"));
        assert!(
            p.stale.is_some(),
            "stale mark for pose '{name}' must survive restart (poses.json overwritten?): {p:?}"
        );
    }
    rig.shutdown().await;
}

// ============================================================================
// 16. Round 4 M1 — Bounded post-rename reconciliation retry + non-recoverable fault
// ============================================================================

async fn wait_for_reconcile_jog_token(rig: &Rig, want: Option<&str>) -> HolderLabel {
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if let Some(rev) = rig.sup.hub().latest().and_then(|s| s.obs.model_rev) {
                if want.is_none_or(|expected| rev.as_str() == expected) {
                    return rev;
                }
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the observation never published the expected jog token")
}

async fn run_reconciling_bounded_retry_and_fault_test(owner: RtOwner) {
    use std::sync::atomic::AtomicU32;

    // 16a. Transient dir-fsync failure for 3 tries (initial + retries 1 & 2 fail; retry 3 succeeds)
    //      -> inhibit is lifted automatically, renamed policy activates, no fault latched.
    let rig = Rig::new(owner, |_| {}).await;
    let _detached = if owner == RtOwner::Executor {
        Some(rig.sup.inner().write().await)
    } else {
        None
    };
    let kin = rig.sup.hub().kin_model();
    let jog_before = if owner == RtOwner::Executor {
        let token = wait_for_reconcile_jog_token(&rig, None).await;
        let hash = kin.active_kin_hash();
        assert_ne!(hash, 0);
        assert_eq!(token.as_str(), format!("{hash:016x}"));
        Some((token, hash))
    } else {
        None
    };

    let attempts = Arc::new(AtomicU32::new(0));
    let attempts_hook = Arc::clone(&attempts);
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        dir_sync_override: Some(Arc::new(move |_| {
            let n = attempts_hook.fetch_add(1, Ordering::AcqRel) + 1;
            if n <= 3 {
                Err(std::io::Error::other(format!("transient dir fsync EIO #{n}")))
            } else {
                Ok(())
            }
        })),
        reconcile_retry_interval: Some(Duration::from_millis(20)),
        reconcile_max_attempts: Some(6),
        ..Default::default()
    });

    let pub0 = rig.sup.published_config().await.unwrap();
    let runtime_box = make_box("transient_reconciled_box", 0.35);
    let (plan, pb, rb, eb) = keepout_plan(
        &rig,
        &pub0,
        vec![runtime_box.clone()],
        pub0.keepout.revision,
        10,
        rig.lease_gen,
        true,
    );
    let err = run_config_commit_detailed(&rig.sup, plan, || Ok(()), move |cfg, act| {
        if let Some(ws) = cfg.config.workspace.as_mut() {
            ws.keepout_boxes = eb;
        }
        cfg.keepout.profile = Some(pb);
        cfg.keepout.runtime_boxes = rb;
        cfg.keepout.runtime = true;
        cfg.keepout.revision = act.revision;
        cfg.workspace_revision = act.workspace_revision;
    })
    .await
    .expect_err("initial dir-fsync failure must return PERSIST_FAILED + Reconciling");

    assert!(err.disk_published);
    assert!(err.reconciling);
    assert!(
        matches!(&err.error, ArmError::Rejected { status: 500, code, .. } if code == "PERSIST_FAILED"),
        "expected 500 PERSIST_FAILED, got {:?}",
        err.error
    );
    // Immediately after initial failure: still Reconciling, motion inhibited, OLD policy active.
    assert!(rig.is_config_inhibited().await, "motion must be inhibited while reconciling");
    assert_eq!(
        rig.hold_state(ConfigDomain::Keepout).await,
        Some(HoldState::Reconciling)
    );
    let pub_during = rig.sup.published_config().await.unwrap();
    assert_eq!(pub_during.keepout.revision, 1, "old policy must stay active before dir fsync succeeds");
    if let Some((_, hash)) = jog_before {
        assert_eq!(kin.active_kin_hash(), hash, "reconciling changed the active model");
    }

    // Wait for bounded retry #3 (4th total dir-fsync call) to succeed and lift the inhibit.
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        if !rig.is_config_inhibited().await && rig.hold_state(ConfigDomain::Keepout).await.is_none() {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for transient reconciliation to lift inhibit (attempts={})",
            attempts.load(Ordering::Acquire)
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(
        attempts.load(Ordering::Acquire) >= 4,
        "expected >= 4 dir-fsync calls (3 failures + 1 success), got {}",
        attempts.load(Ordering::Acquire)
    );
    let pub_after = rig.sup.published_config().await.unwrap();
    assert_eq!(pub_after.keepout.revision, 2, "reconciled keepout revision must activate");
    assert_eq!(pub_after.keepout.runtime_boxes.as_slice(), std::slice::from_ref(&runtime_box));
    if let Some((token, hash)) = jog_before {
        let active = kin.active_kin_hash();
        assert_ne!(active, 0);
        assert_ne!(active, hash, "FinishReconcile kept the previous active model");
        assert_eq!(kin.servo_kin_hash(Some(&json!(token.as_str()))), Err("model_stale"));

        let expected = format!("{active:016x}");
        let observation_token = wait_for_reconcile_jog_token(&rig, Some(&expected)).await;
        assert_eq!(kin.servo_kin_hash(Some(&json!(observation_token.as_str()))), Ok(active));
        let model = rig.sup.kin_model().expect("observed token must have a published model");
        assert_eq!(model.model_rev, observation_token.as_str());
        let mut effective_boxes = pub0.profile_keepout();
        effective_boxes.push(runtime_box);
        assert_eq!(model.snapshot.keepout, effective_boxes);
        assert_eq!(
            model.snapshot.workspace.as_ref().unwrap().keepout_boxes,
            effective_boxes
        );
    }
    let obs_ok = if owner == RtOwner::Legacy {
        let observation = rig.sup.get_observation().await;
        assert!(observation.model_rev.is_none());
        observation
    } else {
        rig.sup.hub().latest().unwrap().obs.clone()
    };
    assert!(obs_ok.fault.is_none(), "transient recovery must not latch a fault: {:?}", obs_ok.fault);

    // Subsequent config commit at the reconciled revision succeeds normally.
    rig.sup.set_config_commit_test_hooks(ConfigCommitTestHooks::default());
    let (plan_next, pb2, rb2, eb2) = keepout_plan(
        &rig,
        &pub_after,
        vec![make_box("post_reconcile_box", 0.45)],
        pub_after.keepout.revision,
        10,
        rig.lease_gen,
        true,
    );
    let next_out = run_config_commit(&rig.sup, plan_next, || Ok(()), move |cfg, act| {
        if let Some(ws) = cfg.config.workspace.as_mut() {
            ws.keepout_boxes = eb2;
        }
        cfg.keepout.profile = Some(pb2);
        cfg.keepout.runtime_boxes = rb2;
        cfg.keepout.runtime = true;
        cfg.keepout.revision = act.revision;
        cfg.workspace_revision = act.workspace_revision;
    })
    .await
    .expect("commit after automatic reconciliation must succeed");
    assert_eq!(next_out.activated.revision, 3);

    rig.assert_executor_zero_alloc("transient dir-fsync reconciliation recovery");
    drop(_detached);
    rig.shutdown().await;

    // 16b. Persistent dir-fsync failure past the bound -> latches clear non-recoverable fault
    //      naming the file, keeps motion inhibited, refuses clear_fault, and STOP/E-stop keep working.
    let rig_p = Rig::new(owner, |_| {}).await;
    let _detached_p = if owner == RtOwner::Executor {
        Some(rig_p.sup.inner().write().await)
    } else {
        None
    };

    let persist_attempts = Arc::new(AtomicU32::new(0));
    let persist_attempts_hook = Arc::clone(&persist_attempts);
    rig_p.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        dir_sync_override: Some(Arc::new(move |_| {
            persist_attempts_hook.fetch_add(1, Ordering::AcqRel);
            Err(std::io::Error::other("persistent EIO on storage"))
        })),
        reconcile_retry_interval: Some(Duration::from_millis(15)),
        reconcile_max_attempts: Some(3),
        ..Default::default()
    });

    let pub_p = rig_p.sup.published_config().await.unwrap();
    let (plan_p, ..) = keepout_plan(
        &rig_p,
        &pub_p,
        vec![make_box("persistent_fail_box", 0.35)],
        pub_p.keepout.revision,
        10,
        rig_p.lease_gen,
        true,
    );
    let err_p = run_config_commit_detailed(&rig_p.sup, plan_p, || Ok(()), |_, _| {})
        .await
        .expect_err("persistent dir-fsync failure must return PERSIST_FAILED + Reconciling");
    assert!(err_p.disk_published && err_p.reconciling);

    // Wait for the bounded retry loop to exhaust (1 initial + 3 retries = 4 calls) and latch fault.
    let fault_deadline = Instant::now() + Duration::from_secs(3);
    let obs_fault = loop {
        let obs = if owner == RtOwner::Legacy {
            rig_p.sup.get_observation().await
        } else {
            rig_p.sup.hub().latest().unwrap().obs.clone()
        };
        if obs.fault.is_some() {
            break obs;
        }
        assert!(
            Instant::now() < fault_deadline,
            "timed out waiting for non-recoverable config fault after bound exhaustion (attempts={})",
            persist_attempts.load(Ordering::Acquire)
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    };

    assert_eq!(
        persist_attempts.load(Ordering::Acquire),
        4,
        "expected 1 initial + 3 bounded retries = 4 dir-fsync attempts"
    );
    let fault = obs_fault.fault.as_ref().expect("fault must be latched");
    assert!(!fault.recoverable, "config persistence fault must be non-recoverable: {fault:?}");
    assert!(
        fault.message.contains("keepout.json"),
        "fault message must name the file (keepout.json), got: {}",
        fault.message
    );
    assert!(
        fault.message.contains("persistent EIO"),
        "fault message must report the underlying failure, got: {}",
        fault.message
    );
    assert!(
        rig_p.is_config_inhibited().await,
        "motion must remain inhibited after fault latch"
    );
    assert_eq!(
        rig_p.hold_state(ConfigDomain::Keepout).await,
        Some(HoldState::Reconciling)
    );

    // clear_fault MUST fail closed while the config persistence fault is latched.
    let clear_failed = if owner == RtOwner::Legacy {
        rig_p.sup.clear_fault().await.is_err()
    } else {
        rig_p
            .sup
            .executor_handle()
            .unwrap()
            .clear_fault_async()
            .await
            .unwrap()
            .is_err()
    };
    assert!(
        clear_failed,
        "clear_fault must refuse to clear a permanently failed config persistence fault"
    );

    // STOP and E-stop MUST still work while the config fault / reconciliation is active.
    let epoch_before_estop = obs_fault.epoch_id;
    if owner == RtOwner::Executor {
        let h = rig_p.sup.executor_handle().unwrap();
        let prev_stop = h.stop_requests().current();
        let next_stop = h.stop_requests().request();
        assert!(next_stop > prev_stop, "STOP must remain functional");
    } else {
        rig_p.sup.stop_motion().await;
    }
    let (_, estop_epoch) = rig_p.sup.trigger_e_stop().await;
    assert!(
        estop_epoch > epoch_before_estop,
        "E-stop must still latch and bump epoch ({estop_epoch} > {epoch_before_estop})"
    );

    rig_p.assert_executor_zero_alloc("persistent dir-fsync exhaustion + fault latch + E-stop");
    drop(_detached_p);
    rig_p.shutdown().await;

    // 16c. E-stop arriving DURING active reconciliation retries causes authority recheck on
    //      FinishReconcile to reject activation and latch a non-recoverable fault naming the file.
    let rig_e = Rig::new(owner, |_| {}).await;
    let _detached_e = if owner == RtOwner::Executor {
        Some(rig_e.sup.inner().write().await)
    } else {
        None
    };

    let estop_sync_calls = Arc::new(AtomicU32::new(0));
    let estop_sync_hook = Arc::clone(&estop_sync_calls);
    let allow_sync = Arc::new(AtomicBool::new(false));
    let allow_sync_hook = Arc::clone(&allow_sync);
    rig_e.sup.set_config_commit_test_hooks(ConfigCommitTestHooks {
        dir_sync_override: Some(Arc::new(move |_| {
            estop_sync_hook.fetch_add(1, Ordering::AcqRel);
            if allow_sync_hook.load(Ordering::Acquire) {
                Ok(())
            } else {
                Err(std::io::Error::other("paused dir fsync awaiting estop"))
            }
        })),
        reconcile_retry_interval: Some(Duration::from_millis(15)),
        reconcile_max_attempts: Some(30),
        ..Default::default()
    });

    let pub_e = rig_e.sup.published_config().await.unwrap();
    let (plan_e, ..) = keepout_plan(
        &rig_e,
        &pub_e,
        vec![make_box("estop_during_reconcile_box", 0.35)],
        pub_e.keepout.revision,
        10,
        rig_e.lease_gen,
        true,
    );
    let err_e = run_config_commit_detailed(&rig_e.sup, plan_e, || Ok(()), |_, _| {})
        .await
        .expect_err("initial dir-fsync failure enters Reconciling");
    assert!(err_e.reconciling);

    // Fire E-stop while Reconciling, THEN let dir-fsync succeed -> authority recheck MUST fail
    // closed without activating the new keepout policy and latch the non-recoverable config fault.
    let _ = rig_e.sup.trigger_e_stop().await;
    allow_sync.store(true, Ordering::Release);

    let estop_deadline = Instant::now() + Duration::from_secs(3);
    loop {
        let obs = if owner == RtOwner::Legacy {
            rig_e.sup.get_observation().await
        } else {
            rig_e.sup.hub().latest().unwrap().obs.clone()
        };
        if obs
            .fault
            .as_ref()
            .is_some_and(|f| !f.recoverable && f.message.contains("keepout.json"))
        {
            break;
        }
        assert!(
            Instant::now() < estop_deadline,
            "timed out waiting for post-estop reconciliation fault (last fault: {:?})",
            obs.fault
        );
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(rig_e.is_config_inhibited().await);
    assert_eq!(
        rig_e.sup.published_config().await.unwrap().keepout.revision,
        1,
        "keepout must NOT activate after E-stop revoked authority during reconciliation"
    );
    rig_e.assert_executor_zero_alloc("E-stop during reconciliation rejects FinishReconcile");
    drop(_detached_e);
    rig_e.shutdown().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn reconciling_transient_dir_sync_recovers_and_persistent_failure_latches_fault_legacy() {
    run_reconciling_bounded_retry_and_fault_test(RtOwner::Legacy).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn reconciling_transient_dir_sync_recovers_and_persistent_failure_latches_fault_executor() {
    run_reconciling_bounded_retry_and_fault_test(RtOwner::Executor).await;
}

// ============================================================================
// 17. C-F1 Part 1: Calibration apply/restore & software joint-zero/restore
//     on the executor config worker (WS replay parity, boundary 1 & 2 FS faults,
//     stop/lease/operator revocation, motion block until reconcile, 0 RT allocs)
// ============================================================================

fn normalize_calib_reply_for_parity(mut v: Value) -> Value {
    fn walk(val: &mut Value) {
        match val {
            Value::Object(map) => {
                for (k, v) in map.iter_mut() {
                    if matches!(
                        k.as_str(),
                        "backup" | "log" | "restored" | "at" | "set_at"
                    ) && v.is_string()
                    {
                        *v = json!(format!("<{k}>"));
                        continue;
                    }
                    walk(v);
                }
            }
            Value::Array(arr) => {
                for x in arr.iter_mut() {
                    walk(x);
                }
            }
            _ => {}
        }
    }
    walk(&mut v);
    v
}

fn sample_apply_body(dry_run: bool, with_kinematics: bool) -> Value {
    let valid_q = armd::kinematics::r_to_quat(
        &armd::chain::ArmModel::REBOT_DEV_ARM.cam_mount(false, 0.0, -25.0),
    );
    let mut body = json!({
        "dry_run": dry_run,
        "solved_at": "2026-11-25T00:00:00Z",
        "camera_mount": {
            "offset_m": [0.01, -0.02, 0.05],
            "q_end_cam": valid_q
        },
        "intrinsics": {
            "fx": 831.5, "fy": 830.0, "cx": 321.0, "cy": 179.0,
            "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0,
            "width": 640, "height": 360
        },
        "table_z_m": 0.012
    });
    if with_kinematics {
        body["kinematics"] = json!({
            "joints": [
                {"offset_rad": 0.0, "scale": 0.0},
                {"offset_rad": 0.01, "scale": 0.0},
                {"offset_rad": -0.01, "scale": 0.0},
                {"offset_rad": 0.0, "scale": 0.0},
                {"offset_rad": 0.0, "scale": 0.0},
                {"offset_rad": 0.0, "scale": 0.0}
            ]
        });
    }
    body
}
