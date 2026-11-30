#![cfg(feature = "testing")]

use std::process::Command;

#[test]
fn packaged_saved_owner_resolves_before_any_socket_is_opened() {
    let k92 = include_str!("../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");
    assert!(!k92.contains("--owner"));
    assert!(k92.contains("ARMD_APP_CONFIG=\"$CONFIG_JSON\" start-stop-daemon"));
    let dir = tempfile::tempdir().unwrap();
    let config = dir.path().join("rebot-teleop.config.json");
    let cases = [
        (
            r#"{"arm":{"armd_owner":" legacy "}}"#,
            "",
            None,
            false,
            "executor",
            "explicit_config",
        ),
        (
            r#"{"arm":{"armd_owner":null},"armd_owner":"legacy"}"#,
            "",
            None,
            false,
            "executor",
            "explicit_config",
        ),
        (
            r#"{"armd_owner":"legacy"}"#,
            "executor",
            None,
            false,
            "executor",
            "explicit_env",
        ),
        (
            r#"{"armd_owner":"legacy"}"#,
            "legacy",
            Some("executor"),
            false,
            "executor",
            "explicit_cli",
        ),
        (
            r#"{"armd_owner":"legacy"}"#,
            "",
            None,
            true,
            "executor",
            "auto_qualified",
        ),
        ("{malformed", "", None, false, "executor", "auto_qualified"),
    ];
    for (data, env, cli, off, effective, reason) in cases {
        std::fs::write(&config, data).unwrap();
        let mut command = Command::new(env!("CARGO_BIN_EXE_armd"));
        command
            .env("ARMD_RT_OWNER", env)
            .env(
                "ARMD_APP_CONFIG",
                if off {
                    std::path::Path::new(" OfF ")
                } else {
                    &config
                },
            )
            .env("ARMD_BIND_HOST", "invalid-before-bind")
            .env("RUST_LOG", "info")
            .args([
                "--follower",
                "rebot-dm",
                "--port",
                "0",
                "--log-dir",
                "off",
                "--blackbox-dir",
                "off",
                "--episodes-dir",
                "off",
            ]);
        if let Some(cli) = cli {
            command.args(["--owner", cli]);
        }
        let output = command.output().unwrap();
        let log = format!(
            "{}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
        assert!(
            log.contains(&format!("effective={effective} reason={reason}")),
            "{log}"
        );
        assert!(log.contains("Invalid ARMD_BIND_HOST"), "{log}");
        if reason == "explicit_config" {
            let warning = log.lines().find(|line| line.contains("Saved owner setting `legacy`")).unwrap();
            assert!(warning.contains(config.to_str().unwrap()), "{warning}");
            let key = if data.contains("null") { "(armd_owner)" } else { "(arm.armd_owner)" };
            assert!(warning.contains(key), "{warning}");
        } else {
            assert!(!log.contains("Saved owner setting `legacy`"), "{log}");
        }
        if data == "{malformed" {
            assert!(
                log.contains(&format!("Malformed app config {}", config.display())),
                "{log}"
            );
        }
        assert_eq!(std::fs::read_to_string(&config).unwrap(), data);
    }
}
