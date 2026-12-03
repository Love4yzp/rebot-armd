//! Production owner selection invariants for the 1.6.3 cutover.

use armd::model::ArmConfig;
use armd::rt_core::executor::{resolve_startup_owner, RtOwner, ADAPTER_STATUS};
use std::path::Path;

#[test]
#[cfg(target_os = "linux")]
fn so_arm101_requires_feetech_profile_configuration_without_opt_in() {
    let mut config = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    assert!(config.feetech.take().is_some());

    let error = resolve_startup_owner(None, None, None, "so-arm101", &config).unwrap_err();
    assert_eq!(error, "so-arm101 requires feetech configuration in profile");
}

#[test]
fn resolve_startup_owner_never_yields_legacy() {
    let values = [
        None,
        Some("auto"),
        Some("executor"),
        Some("legacy"),
        Some(" legacy "),
        Some("Legacy"),
        Some(""),
        Some("invalid"),
    ];
    let mut config = ArmConfig::rebot_dm();
    let mut successes = 0;
    for dof in [1, 6, 7, 8, 9, usize::MAX] {
        config.dof = dof;
        for follower in ADAPTER_STATUS
            .iter()
            .map(|(name, _)| *name)
            .chain(["unknown"])
        {
            for cli in values {
                for env in values {
                    for saved in values {
                        if let Ok(resolved) =
                            resolve_startup_owner(cli, env, saved, follower, &config)
                        {
                            assert_eq!(resolved.effective, RtOwner::Executor);
                            assert!(!resolved.reason.is_fallback());
                            successes += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(
        successes > 0,
        "the matrix must exercise successful startup decisions"
    );
}

#[test]
fn daemon_and_api_have_no_legacy_launch_or_handback() {
    fn check(path: &Path) {
        if path.is_dir() {
            for entry in path.read_dir().unwrap() {
                check(&entry.unwrap().path());
            }
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            let source = std::fs::read_to_string(path).unwrap();
            for forbidden in [
                "spawn_legacy_control_loop",
                "RtOwner::Legacy",
                "handback_to_legacy",
            ] {
                assert!(!source.contains(forbidden), "{path:?} contains {forbidden}");
            }
        }
    }
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    check(&src.join("main.rs"));
    check(&src.join("main_cli.rs"));
    check(&src.join("api"));
}
