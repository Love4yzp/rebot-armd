use armd::model::Capabilities;
use armd::ArmConfig;

fn check_caps(caps: Capabilities, allowed: bool) {
    assert_eq!(caps.grasp_backends.iter().any(|b| b.name == "ibvs_mask"), allowed);
    let wire = serde_json::to_value(&caps).unwrap();
    assert_eq!(wire.get("ibvs_simulation"), allowed.then_some(&serde_json::Value::Bool(true)));
    assert_eq!(serde_json::from_value::<Capabilities>(wire).unwrap(), caps);
}

#[test]
fn profile_alone_never_advertises_ibvs() {
    check_caps(Capabilities::from_config(&ArmConfig::rebot_dm()), false);
}

#[cfg(feature = "ibvs-mask")]
mod enabled {
    use super::*;
    use armd::driver::{ArmDriver, ArmDriverError, JointTarget};
    use armd::model::JointState;
    use armd::rt_core::executor::ExecutorConfig;
    use armd::{ArmError, ArmSupervisor};
    use std::sync::Arc;
    use std::time::Duration;

    struct TestDriver(bool);

    impl ArmDriver for TestDriver {
        fn is_simulator(&self) -> bool { self.0 }

        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            panic!("unexpected feedback read")
        }

        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
            panic!("unexpected motion")
        }

        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
            panic!("unexpected torque change")
        }
    }

    async fn check_owner(sup: &ArmSupervisor, allowed: bool) {
        check_caps(sup.schema().await.unwrap().capabilities, allowed);
        check_caps(sup.published_config().await.unwrap().capabilities(), allowed);
        let result = sup.require_ibvs_simulation().await;
        if allowed {
            result.unwrap();
        } else {
            assert!(matches!(result, Err(ArmError::Rejected { status: 403, code, .. }) if code == "UNSUPPORTED"));
        }
    }

    #[tokio::test]
    async fn legacy_requires_matching_transport_and_explicit_follower() {
        for (name, driver, allowed) in [
            (None, None, false),
            (Some("mock"), None, true),
            (Some("sim"), None, false),
            (Some("sim"), Some(false), false),
            (Some("sim"), Some(true), true),
            (Some("mock"), Some(false), false),
            (Some("mock"), Some(true), false),
            (Some("rebot-dm"), Some(true), false),
            (Some("unknown"), None, false),
        ] {
            let mut sup = ArmSupervisor::new(ArmConfig::rebot_dm());
            if let Some(simulator) = driver {
                sup = sup.with_driver(Box::new(TestDriver(simulator)));
            }
            if let Some(name) = name {
                sup.set_follower(name).await;
            }
            check_owner(&sup, allowed).await;
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn executor_checks_published_authority() {
        for (name, allowed) in [("mock", true), ("sim", false), ("unknown", false)] {
            let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
            sup.set_follower(name).await;
            let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
            let hub = sup.hub();
            tokio::time::timeout(Duration::from_secs(2), async {
                while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            }).await.unwrap();
            check_owner(&sup, allowed).await;
            handle.stop_and_join();
            assert!(sup.require_ibvs_simulation().await.is_err());
        }
    }

    #[test]
    fn binary_rejects_implicit_or_non_simulated_followers_before_config() {
        let dir = tempfile::tempdir().unwrap();
        for args in [&[][..], &["--follower", "rebot-dm"], &["--follower", "unknown"], &["camera-conf"]] {
            let output = std::process::Command::new(env!("CARGO_BIN_EXE_armd"))
                .env_clear()
                .current_dir(dir.path())
                .args(args)
                .args(["--log-dir", "off", "--config", "missing.json"])
                .output()
                .unwrap();
            assert!(!output.status.success());
            let stderr = String::from_utf8_lossy(&output.stderr);
            let reason = if args == ["camera-conf"] {
                "camera-conf is unavailable"
            } else {
                "ibvs-mask requires explicit --follower"
            };
            assert!(stderr.contains(reason), "{stderr}");
        }
        let camera = std::process::Command::new(env!("CARGO_BIN_EXE_armd"))
            .env_clear()
            .env("ARMD_CAMERA_ORIENTATION", "on")
            .current_dir(dir.path())
            .args(["--follower", "mock", "--log-dir", "off", "--config", "missing.json"])
            .output()
            .unwrap();
        assert!(!camera.status.success());
        assert!(String::from_utf8_lossy(&camera.stderr).contains("camera orientation is unavailable"));
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }
}
