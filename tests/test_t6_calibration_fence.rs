use std::sync::Arc;
use std::time::Duration;

use armd::gripper_baseline::{FreeTorqueBaseline, MoveSamples};
use armd::gripper_calib::CalibrationCandidate;
use armd::rt_core::executor::{ExecutorConfig, MaintenanceOp, MaintenanceResult};
use armd::{ArmConfig, ArmSupervisor};

#[tokio::test]
async fn fenced_owner_refuses_calibration_maintenance_and_keeps_baseline_generation() {
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let handle = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    let read_generation = || async {
        match handle
            .call_maintenance_async(MaintenanceOp::BaselineGeneration)
            .await
            .unwrap()
        {
            MaintenanceResult::BaselineGeneration(generation) => generation,
            _ => panic!("unexpected baseline generation reply"),
        }
    };
    let generation = read_generation().await;
    supervisor
        .internal_fault_lane()
        .latch_control_safe_hold_fence();

    let stroke = handle
        .call_maintenance_async(MaintenanceOp::TakeCalibrationStroke {
            action: 1,
            child_seq: 1,
            fresh_samples: vec![MoveSamples::default()],
        })
        .await
        .unwrap();
    assert!(matches!(
        stroke,
        MaintenanceResult::CalibrationStrokeTaken(Err("SAFE_HOLD"))
    ));

    let baseline = FreeTorqueBaseline::new(0.0, -5.7, None, None, None);
    let stage = handle
        .call_maintenance_async(MaintenanceOp::StageCalibrationBaseline {
            action: 1,
            candidate: Box::new(CalibrationCandidate::new(baseline.clone(), generation)),
        })
        .await
        .unwrap();
    assert!(matches!(
        stage,
        MaintenanceResult::CalibrationBaselineStaged(Err("SAFE_HOLD"))
    ));
    let store = handle
        .call_maintenance_async(MaintenanceOp::StoreBaseline {
            baseline,
            expected_generation: generation,
        })
        .await
        .unwrap();
    assert!(matches!(store, MaintenanceResult::BaselineStored(false)));
    assert_eq!(read_generation().await, generation);

    handle.stop_and_join();
}

#[tokio::test]
async fn baseline_write_failure_retries_and_shutdown_keeps_last_successful_file() {
    use armd::gripper_calib::step_baseline_persister_once;

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("baseline.json");
    std::fs::create_dir(&path).unwrap();
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let previous = {
        let mut inner = supervisor.inner().write().await;
        let policy = inner.config.gripper_policy.as_ref().unwrap();
        let mut baseline = FreeTorqueBaseline::new(
            policy.closed_rad,
            policy.open_rad,
            Some(inner.config.active_tool.id.clone()),
            Some(inner.config.active_tool.config_digest.clone()),
            Some("calibration-test".into()),
        );
        baseline.open_moves = 14;
        inner.follower = Some("calibration-test".into());
        inner.gripper_baseline_path = Some(path.clone());
        inner.gripper_baseline = Some(baseline.clone());
        inner.gripper_baseline_dirty = true;
        baseline
    };
    let handle = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();

    // Renaming a file over this directory fails. The owner must retain dirty for the retry.
    assert!(step_baseline_persister_once(&supervisor).await);
    assert!(path.is_dir());
    assert!(
        handle
            .take_baseline_pending_async()
            .await
            .unwrap()
            .dirty
    );
    std::fs::remove_dir(&path).unwrap();
    assert!(step_baseline_persister_once(&supervisor).await);
    let contents = std::fs::read(&path).unwrap();
    assert_eq!(
        serde_json::from_slice::<FreeTorqueBaseline>(&contents).unwrap(),
        previous
    );

    let flushed = handle.take_baseline_pending_async().await.unwrap();
    assert!(!flushed.dirty);
    let mut next = previous;
    next.open_moves = 15;
    assert!(handle
        .store_baseline_async(next, flushed.generation)
        .await
        .unwrap());
    let old_ack = handle
        .call_maintenance_async(MaintenanceOp::AcknowledgeBaselineWrite {
            generation: flushed.generation,
        })
        .await
        .unwrap();
    assert!(matches!(
        old_ack,
        MaintenanceResult::BaselineWriteAcknowledged(false)
    ));
    let unflushed = handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(unflushed.generation, flushed.generation + 1);
    assert_eq!(unflushed.current.unwrap().open_moves, 15);
    assert!(unflushed.dirty);

    handle.stop_and_join();
    assert_eq!(std::fs::read(&path).unwrap(), contents);
}

#[test]
fn fenced_owner_refuses_lease_mutations_without_blocking_release() {
    use std::time::Instant;

    use armd::auth::OperatorGrant;
    use armd::model::HolderLabel;
    use armd::rt_core::broker::{BootId, ClientId};
    use armd::rt_core::ids::ArmId;
    use armd::rt_core::requests::lease::{
        apply_conn_lifecycle, install_lease_acquire, install_lease_preempt, install_lease_release,
        renew_lease_heartbeat_at, ConnectionHandle, LeaseAcquire, LeaseInstallCtx, LeaseOutcome,
        LeasePreempt, LeaseRelease, LifecycleCmd, LifecycleReply,
    };
    use armd::supervisor::SupervisorInner;

    let mut owner = SupervisorInner::new(ArmConfig::rebot_dm());
    let now = Instant::now();
    let ctx = |id| LeaseInstallCtx {
        expected_arm: ArmId(0),
        expected_boot: BootId(1),
        stamp_arm: ArmId(0),
        stamp_boot: BootId(1),
        now,
        request_id: id,
        client: ClientId(id),
        deadline: now + Duration::from_secs(1),
        enforce_single_use: false,
    };
    for id in [1, 2] {
        assert!(matches!(
            apply_conn_lifecycle(
                &mut owner,
                LifecycleCmd::Open {
                    seq: id,
                    conn_id: id
                },
                now
            ),
            LifecycleReply::Opened { result: Ok(()), .. }
        ));
    }
    let holder = ConnectionHandle::from_ws_id(1).unwrap();
    let rival = ConnectionHandle::from_ws_id(2).unwrap();
    let acquire = LeaseAcquire {
        connection: holder,
        label: HolderLabel::new("holder"),
        has_label: true,
    };
    let LeaseOutcome::Granted { generation, .. } =
        install_lease_acquire(&mut owner, &acquire, &ctx(1)).unwrap()
    else {
        panic!("expected initial lease grant");
    };
    let acquired_at = owner.active_lease.as_ref().unwrap().acquired_at;
    let last_heartbeat = owner.last_heartbeat;
    owner.internal_fault_lane.latch_control_safe_hold_fence();

    assert_eq!(
        install_lease_acquire(
            &mut owner,
            &LeaseAcquire {
                label: HolderLabel::new("renamed"),
                ..acquire
            },
            &ctx(1),
        )
        .unwrap_err(),
        "SAFE_HOLD"
    );
    assert_eq!(
        install_lease_preempt(
            &mut owner,
            &LeasePreempt {
                connection: rival,
                label: HolderLabel::new("rival"),
                operator: OperatorGrant::unenforced(),
            },
            &ctx(2),
        )
        .unwrap_err(),
        "SAFE_HOLD"
    );
    assert_eq!(
        renew_lease_heartbeat_at(
            &mut owner,
            1,
            None,
            generation,
            now + Duration::from_millis(1)
        ),
        Err("SAFE_HOLD")
    );
    let active = owner.active_lease.as_ref().unwrap();
    assert_eq!(active.generation, generation);
    assert_eq!(active.label, "holder");
    assert_eq!(active.acquired_at, acquired_at);
    assert_eq!(owner.last_heartbeat, last_heartbeat);

    install_lease_release(
        &mut owner,
        &LeaseRelease {
            connection: holder,
            generation,
        },
        &ctx(1),
    )
    .unwrap();
    assert!(owner.active_lease.is_none());
    assert_eq!(
        install_lease_acquire(&mut owner, &acquire, &ctx(1)).unwrap_err(),
        "SAFE_HOLD"
    );
}

#[cfg(feature = "testing")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn baseline_directory_sync_eio_keeps_dirty_and_rejects_a_stale_snapshot() {
    use armd::gripper_calib::{step_baseline_persister_once, step_baseline_persister_with_write_gate};

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("baseline.json");
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let previous = {
        let mut inner = supervisor.inner().write().await;
        let policy = inner.config.gripper_policy.as_ref().unwrap();
        let mut baseline = FreeTorqueBaseline::new(
            policy.closed_rad,
            policy.open_rad,
            Some(inner.config.active_tool.id.clone()),
            Some(inner.config.active_tool.config_digest.clone()),
            Some("calibration-test".into()),
        );
        baseline.open_moves = 14;
        inner.follower = Some("calibration-test".into());
        inner.gripper_baseline_path = Some(path.clone());
        inner.gripper_baseline = Some(baseline.clone());
        inner.gripper_baseline_dirty = true;
        std::fs::write(&path, serde_json::to_string_pretty(&baseline).unwrap()).unwrap();
        baseline
    };
    let handle = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();

    let old = handle.take_baseline_pending_async().await.unwrap();
    let (snapshot_ready, ready) = tokio::sync::oneshot::channel();
    let (resume_stale, resume) = std::sync::mpsc::channel();
    let sup = supervisor.clone();
    let stale = tokio::spawn(async move {
        step_baseline_persister_with_write_gate(
            &sup,
            move || {
                snapshot_ready.send(()).unwrap();
                resume.recv_timeout(Duration::from_secs(10)).unwrap();
            },
            async { panic!("stale baseline was authorized for dispatch") },
        )
        .await
    });
    tokio::time::timeout(Duration::from_secs(5), ready).await.unwrap().unwrap();

    let mut next = previous;
    next.open_moves = 15;
    assert!(handle.store_baseline_async(next.clone(), old.generation).await.unwrap());
    let expected = serde_json::to_string_pretty(&next).unwrap();
    armd::persist::arm_test_atomic_dir_sync_eio(path.clone());
    assert!(step_baseline_persister_once(&supervisor).await);
    assert_eq!(std::fs::read(&path).unwrap(), expected.as_bytes());
    let failed = handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(failed.generation, old.generation + 1);
    assert_eq!(failed.current, Some(next.data_snapshot()));
    assert!(failed.dirty, "rename alone must not acknowledge the generation");

    resume_stale.send(()).unwrap();
    assert!(tokio::time::timeout(Duration::from_secs(5), stale).await.unwrap().unwrap());
    assert_eq!(std::fs::read(&path).unwrap(), expected.as_bytes());
    assert!(handle.take_baseline_pending_async().await.unwrap().dirty);

    assert!(step_baseline_persister_once(&supervisor).await);
    let retried = handle.take_baseline_pending_async().await.unwrap();
    assert_eq!(retried.generation, failed.generation);
    assert_eq!(retried.current, failed.current);
    assert!(!retried.dirty);
    assert_eq!(std::fs::read(&path).unwrap(), expected.as_bytes());
    handle.stop_and_join();
}
