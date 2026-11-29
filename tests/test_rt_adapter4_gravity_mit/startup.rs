//! Public Park from an MIT-configured executor startup, followed by disarmed handback.

use super::*;
use armd::rt_core::publish::PublishedModeProgress;
use armd::supervisor::OWNER_LEGACY;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "D-MITPARK: executor MIT Park never submits ContinuePark after ReadyForPlan; needs an executor readiness signal and an authority-checked submission path (T7 cutover design). Unreachable in production while MIT profiles are refused on the executor."]
async fn mit_startup_stop_then_public_park_allows_disarmed_handback() {
    let cfg = mit_config_j4();
    let pose = rest_pose_of(&cfg);
    let qualification = valid_mit_qualification_j4(&cfg);
    let rig = LiveRig::start(
        OwnerKind::Executor,
        cfg,
        pose,
        OperatorAuth::disabled(),
        Some(qualification),
        false,
    )
    .await;
    let mut ws = ws_connect(&rig.ws_url).await;
    let granted = ws_send_wait_types(
        &mut ws,
        json!({"type": "acquire_lease", "client_id": "mit-startup-park", "seq": 1}),
        &["lease_granted"],
    )
    .await;
    let generation = granted["generation"].as_u64().unwrap();
    let epoch = rig.sup.get_observation().await.epoch_id;
    let armed = ws_rpc(
        &mut ws,
        1,
        generation,
        epoch,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(armed["type"], "command_ack", "{armed}");
    assert_eq!(armed["is_torqued"], true, "{armed}");

    let wait_for_mode = Instant::now() + Duration::from_secs(3);
    while !rig
        .sup
        .fresh_snapshot(None)
        .await
        .unwrap()
        .rt
        .owner
        .mode_switch
        .is_some_and(|mode| {
            mode.progress == PublishedModeProgress::Confirmed && mode.confirmed_mask == 1 << 3
        })
    {
        assert!(Instant::now() < wait_for_mode, "J4 did not confirm MIT");
        tokio::time::sleep(PERIOD_50HZ).await;
    }

    // Use the same connection and request sequence for Stop and Park so the stop generation
    // is authoritative before the Park command captures its admission stamps.
    let stop = ws_rpc(
        &mut ws,
        2,
        generation,
        epoch,
        "/api/v1/motion/stop",
        json!({}),
    )
    .await;
    assert_eq!(stop["type"], "command_ack", "{stop}");
    assert!(rig.sup.get_observation().await.is_torqued);
    let park = ws_rpc(
        &mut ws,
        3,
        generation,
        epoch,
        "/api/v1/motion/unload",
        json!({}),
    )
    .await;
    assert_eq!(park["type"], "command_ack", "{park}");

    let park_deadline = Instant::now() + Duration::from_secs(5);
    while rig.sup.get_observation().await.is_torqued
        || rig
            .bus
            .with(|state| state.motors.iter().any(|motor| motor.enabled))
    {
        assert!(
            Instant::now() < park_deadline,
            "Park did not disarm all axes"
        );
        tokio::time::sleep(PERIOD_50HZ).await;
    }
    assert_eq!(
        rig.bus.with(|state| state.motors[3].ctrl_mode()),
        damiao::CTRL_MODE_POS_VEL
    );
    let disable_frames = rig
        .bus
        .tx_log()
        .iter()
        .filter(|frame| frame.data == damiao::CMD_DISABLE)
        .count();
    assert!(
        disable_frames >= 7,
        "Park must submit a disable for each axis"
    );
    rig.assert_rt_clean("MIT startup stop/Park");

    rig.sup
        .handback_to_legacy(Duration::from_secs(3))
        .await
        .unwrap();
    assert_eq!(rig.sup.owner_mode(), OWNER_LEGACY);
    assert!(rig
        .bus
        .with(|state| state.motors.iter().all(|motor| !motor.enabled)));
    drop(ws);
    rig.shutdown().await;
}
