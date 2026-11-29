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
            mark_dirty: true,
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
            .take_baseline_pending_async(false)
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

    let flushed = handle.take_baseline_pending_async(false).await.unwrap();
    assert!(!flushed.dirty);
    let mut next = previous;
    next.open_moves = 15;
    assert!(handle
        .store_baseline_async(next, flushed.generation, true)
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
    let unflushed = handle.take_baseline_pending_async(false).await.unwrap();
    assert_eq!(unflushed.generation, flushed.generation + 1);
    assert_eq!(unflushed.current.unwrap().open_moves, 15);
    assert!(unflushed.dirty);

    handle.stop_and_join();
    assert_eq!(std::fs::read(&path).unwrap(), contents);
}
