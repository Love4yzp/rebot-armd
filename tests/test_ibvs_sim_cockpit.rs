//! Local cockpit fixture. ARMD_TEST_IBVS_COCKPIT=1 keeps the loopback server up for 60 s.
#![cfg(feature = "ibvs-mask")]

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

use armd::api::proxy::DetectorUpstream;
use armd::camera_orientation::{self as co, BoxFut, VisionPort};
use armd::model::JawOpening;
use armd::rt_core::executor::ExecutorConfig;
use armd::{ArmConfig, ArmSupervisor, OperatorAuth};
use serde_json::{json, Value};
use tokio::net::TcpListener;

struct SimVision(AtomicU64);

impl VisionPort for SimVision {
    fn status(&self) -> BoxFut<'_, Result<Value, String>> {
        let frame = self.0.fetch_add(1, Ordering::Relaxed) + 1;
        Box::pin(async move {
            Ok(json!({
                "instance_id": "ibvs-cockpit",
                "camera_orientation": {"effective":"deg0","frame_seq":frame}
            }))
        })
    }

    fn restart(&self, _: Duration) -> BoxFut<'_, Result<(), String>> {
        Box::pin(async { Err("restart disabled in cockpit fixture".into()) })
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cockpit_serves_camera_and_ibvs_on_mock() {
    let dir = tempfile::tempdir().unwrap();
    let mut config = ArmConfig::rebot_dm();
    config.camera_mount.offset_m = Some([-0.0731, 0.0005, 0.0660]);
    config.gripper_policy.as_mut().unwrap().jaw_opening = Some(JawOpening {
        calibrated: true,
        ..JawOpening::sim_default()
    });
    let supervisor = Arc::new(ArmSupervisor::new(config));
    supervisor.set_follower("mock").await;
    let service = co::Service::new(
        co::Settings {
            conf_path: dir.path().join("camera.conf"),
            monitor_poll: Duration::from_millis(100),
            ..co::Settings::default()
        },
        Arc::new(SimVision(AtomicU64::new(0))),
    );
    service.start(&supervisor);
    let handle = supervisor
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    let hub = supervisor.hub();
    tokio::time::timeout(Duration::from_secs(5), async {
        while co::view().is_err() || hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("camera and mock executor ready");

    // Give the production router explicit local dependencies, ignoring device URLs and paths.
    let stub = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let detector =
        DetectorUpstream::parse(&format!("http://{}", stub.local_addr().unwrap())).unwrap();
    let stub_server = tokio::spawn(async move {
        let app =
            axum::Router::new().fallback(|| async { axum::http::StatusCode::SERVICE_UNAVAILABLE });
        axum::serve(stub, app).await.unwrap();
    });
    let setup_path = Some(dir.path().join("grasp_setup.json"));
    let grasp = armd::grasp::GraspDeps::http(detector.clone(), setup_path.clone());
    let calibration = armd::calibration::CalibrationDeps::new(
        dir.path().join("calibration.json"),
        setup_path,
        detector.clone(),
    );
    let router = armd::api::create_router_calibration(
        supervisor.clone(),
        detector,
        grasp,
        Default::default(),
        calibration,
        OperatorAuth::disabled(),
    );
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        axum::serve(
            listener,
            router.into_make_service_with_connect_info::<std::net::SocketAddr>(),
        )
        .await
        .unwrap();
    });
    let client = reqwest::Client::builder()
        .no_proxy()
        .timeout(Duration::from_secs(3))
        .build()
        .unwrap();
    let get = |path: &'static str| {
        let req = client.get(format!("http://{addr}/api/v1/{path}"));
        async move {
            req.send()
                .await
                .unwrap()
                .error_for_status()
                .unwrap()
                .json::<Value>()
                .await
                .unwrap()
        }
    };
    let schema = get("observation/schema").await;
    let caps = &schema["capabilities"];
    assert_eq!(caps["camera_orientation"]["version"], 1);
    assert_eq!(caps["ibvs_simulation"], true);
    assert!(caps["grasp_backends"]
        .as_array()
        .unwrap()
        .iter()
        .any(|entry| entry["name"] == "ibvs_mask" && entry["available"] == true));
    let camera = get("vision/orientation").await;
    assert_eq!(camera["state"], "ready");
    assert_eq!(camera["generation"]["instance_id"], "ibvs-cockpit");
    if std::env::var("ARMD_TEST_IBVS_COCKPIT").as_deref() == Ok("1") {
        println!("IBVS_COCKPIT_URL=http://{addr}");
        tokio::time::sleep(Duration::from_secs(60)).await;
    }
    server.abort();
    stub_server.abort();
    handle.stop_and_join();
    co::disable_gate();
}
