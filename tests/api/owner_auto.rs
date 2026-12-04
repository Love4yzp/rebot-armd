//! Startup control-loop owner selection (`Auto` default) matrix, CLI/env/config precedence,
//! ineligible explicit-executor refusals, observation/diagnostics exposure, and cockpit rules.

use std::io::{BufRead, BufReader};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use armd::rt_core::executor::{resolve_startup_owner, OwnerSource, RequestedRtOwner, RtOwner};
use armd::{ArmConfig, EffectiveOwner, OwnerReason};
use serde_json::Value;

struct ChildGuard(Child);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn mit_configured_rebot_dm() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    let jt = cfg
        .joint_tracking
        .as_mut()
        .expect("rebot_dm has joint_tracking seed");
    jt.enabled = true;
    jt.joints[0].strategy = armd::model::TrackingStrategy::Mit;
    jt.joints[0].kp = 10.0;
    jt.joints[0].kd = 0.5;
    jt.joints[0].effort_limit_nm = 5.0;
    jt.joints[0].hold_kp = Some(10.0);
    jt.joints[0].hold_kd = Some(0.5);
    cfg
}

fn mit_configured_rebot_dm_json() -> String {
    let mut cfg = mit_configured_rebot_dm();
    // Ensure valid config before serializing.
    cfg.validate().expect("MIT test profile must validate");
    serde_json::to_string_pretty(&cfg).unwrap()
}

fn spawn_armd_and_wait_port(
    args: &[&str],
    envs: &[(&str, &str)],
    remove_envs: &[&str],
) -> (
    ChildGuard,
    u16,
    std::sync::Arc<std::sync::Mutex<Vec<String>>>,
) {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_armd"));
    cmd.args(args)
        .args([
            "--port",
            "0",
            "--no-operator-auth",
            "--log-dir",
            "off",
            "--blackbox-dir",
            "off",
            "--episodes-dir",
            "off",
        ])
        .env_remove("PORT")
        .env_remove("ARMD_RT_OWNER")
        .env_remove("ARMD_FEETECH_QUALIFICATION")
        .env("RUST_LOG", "armd=info")
        .env("ARMD_APP_CONFIG", "off")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    for k in remove_envs {
        cmd.env_remove(k);
    }
    for (k, v) in envs {
        cmd.env(k, v);
    }
    let mut child = cmd.spawn().expect("spawn armd");
    let stdout = child.stdout.take().expect("piped stdout");
    let stderr = child.stderr.take().expect("piped stderr");
    let logs = std::sync::Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let logs_out = logs.clone();
    let logs_err = logs.clone();
    let (port_tx, port_rx) = std::sync::mpsc::channel::<u16>();

    std::thread::spawn(move || {
        let mut sent = false;
        for line in BufReader::new(stdout).lines().map_while(Result::ok) {
            if !sent {
                if let Some(idx) = line.find("listening on http://") {
                    let rest = &line[idx + "listening on http://".len()..];
                    if let Some(colon) = rest.rfind(':') {
                        let digits: String = rest[colon + 1..]
                            .chars()
                            .take_while(|c| c.is_ascii_digit())
                            .collect();
                        if let Ok(port) = digits.parse::<u16>() {
                            let _ = port_tx.send(port);
                            sent = true;
                        }
                    }
                }
            }
            logs_out.lock().unwrap().push(line);
        }
    });
    std::thread::spawn(move || {
        for line in BufReader::new(stderr).lines().map_while(Result::ok) {
            logs_err.lock().unwrap().push(line);
        }
    });

    let guard = ChildGuard(child);
    let port = port_rx
        .recv_timeout(Duration::from_secs(10))
        .unwrap_or_else(|_| {
            panic!(
                "armd did not listen in time; logs:\n{}",
                logs.lock().unwrap().join("\n")
            )
        });
    assert!(
        port != 18765 && port != 18001 && port != 18990,
        "test must never bind forbidden ports, got {port}"
    );
    (guard, port, logs)
}

fn run_armd_expect_fail(args: &[&str], envs: &[(&str, &str)]) -> String {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_armd"));
    cmd.args(args)
        .args([
            "--port",
            "0",
            "--no-operator-auth",
            "--log-dir",
            "off",
            "--blackbox-dir",
            "off",
            "--episodes-dir",
            "off",
        ])
        .env_remove("PORT")
        .env_remove("ARMD_RT_OWNER")
        .env_remove("ARMD_FEETECH_QUALIFICATION")
        .env("RUST_LOG", "armd=info")
        .env("ARMD_APP_CONFIG", "off")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    for (k, v) in envs {
        cmd.env(k, v);
    }
    let out = cmd.output().expect("run armd");
    assert!(
        !out.status.success(),
        "expected failure for args={args:?} envs={envs:?}, stdout={}, stderr={}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    )
}

#[test]
fn startup_owner_matrix_cli_env_config_auto_by_follower_and_profile() {
    let dm = ArmConfig::rebot_dm();
    let rs = ArmConfig::from_profile_file("profiles/rebot_b601_rs.json").unwrap();
    let fs = ArmConfig::from_profile_file("profiles/star_arm102.json").unwrap();
    let generic = ArmConfig::default();
    let mit_dm = mit_configured_rebot_dm();
    let mut over_dof = ArmConfig::default();
    over_dof.dof = armd::rt_core::mailbox::MAX_DOF + 1;

    let admitted: &[&str] = if cfg!(target_os = "linux") {
        &["rebot-dm", "mock", "sim", "rebot-rs", "fashionstar", "star-arm102"]
    } else {
        &["rebot-dm", "mock", "sim", "rebot-rs"]
    };
    let pending: &[&str] = if cfg!(target_os = "linux") {
        &["so-arm100"]
    } else {
        &["so-arm100", "fashionstar", "star-arm102"]
    };

    for &follower in admitted {
        let cfg = match follower {
            "rebot-dm" => &dm,
            "rebot-rs" => &rs,
            "fashionstar" | "star-arm102" => &fs,
            _ => &generic,
        };
        let default = resolve_startup_owner(None, None, None, follower, cfg).unwrap();
        assert_eq!(default.requested, RequestedRtOwner::Auto);
        assert_eq!(default.source, OwnerSource::Default);
        assert_eq!(default.effective, RtOwner::Executor);
        assert_eq!(default.reason, OwnerReason::AutoQualified);
        assert!(!default.reason.is_fallback());

        let alias = resolve_startup_owner(None, None, Some("legacy"), follower, cfg).unwrap();
        assert_eq!(alias.effective, RtOwner::Executor);
        assert_eq!(alias.source, OwnerSource::Config);
        assert_eq!(alias.reason, OwnerReason::ExplicitConfig);
        assert_eq!(alias.alias_reason, Some("saved_legacy"));
        assert!(!alias.reason.is_fallback());

        for (cli, env, source) in [
            (None, Some("legacy"), OwnerSource::Env),
            (Some("legacy"), Some("executor"), OwnerSource::Cli),
        ] {
            let error =
                resolve_startup_owner(cli, env, Some("executor"), follower, cfg).unwrap_err();
            assert!(
                error.contains("Nothing was opened or sent to the arm"),
                "{source:?}: {error}"
            );
        }

        for (cli, env, source) in [
            (Some("auto"), Some("legacy"), OwnerSource::Cli),
            (None, Some("auto"), OwnerSource::Env),
        ] {
            let result = resolve_startup_owner(cli, env, Some("legacy"), follower, cfg).unwrap();
            assert_eq!(result.source, source);
            assert_eq!(result.effective, RtOwner::Executor);
            assert_eq!(result.reason, OwnerReason::AutoQualified);
            assert_eq!(result.alias_reason, None);
        }

        if matches!(follower, "rebot-dm" | "mock" | "sim") {
            let mit = resolve_startup_owner(None, None, None, follower, &mit_dm).unwrap();
            assert_eq!(mit.effective, RtOwner::Executor);
            assert_eq!(mit.reason, OwnerReason::AutoQualified);
            assert!(!mit.reason.is_fallback());
        }
    }

    for (cli, env, saved, reason) in [
        (
            Some("executor"),
            Some("legacy"),
            Some("legacy"),
            OwnerReason::ExplicitCli,
        ),
        (
            None,
            Some("executor"),
            Some("legacy"),
            OwnerReason::ExplicitEnv,
        ),
        (None, None, Some("executor"), OwnerReason::ExplicitConfig),
    ] {
        for &follower in admitted {
            let cfg = match follower {
                "rebot-rs" => &rs,
                "fashionstar" | "star-arm102" => &fs,
                _ => &mit_dm,
            };
            let result = resolve_startup_owner(cli, env, saved, follower, cfg).unwrap();
            assert_eq!(result.effective, RtOwner::Executor);
            assert_eq!(result.reason, reason);
            assert_eq!(result.alias_reason, None);
        }
        for &follower in pending {
            let error = resolve_startup_owner(cli, env, saved, follower, &generic).unwrap_err();
            assert!(
                error.contains("Nothing was opened or sent to the arm"),
                "{follower}: {error}"
            );
        }
        let error = resolve_startup_owner(cli, env, saved, "mock", &over_dof).unwrap_err();
        assert!(error.contains("DOF"), "{error}");
    }
    let error = resolve_startup_owner(None, None, None, "mock", &over_dof).unwrap_err();
    assert!(error.contains("DOF"), "{error}");
}

#[tokio::test]
async fn binary_startup_precedence_auto_resolution_and_diagnostics() {
    let tmp = tempfile::tempdir().unwrap();
    let app_cfg_legacy = tmp.path().join("app_legacy.json");
    std::fs::write(&app_cfg_legacy, r#"{"arm":{"armd_owner":"legacy"}}"#).unwrap();
    let app_cfg_exec = tmp.path().join("app_exec.json");
    std::fs::write(&app_cfg_exec, r#"{"arm":{"armd_owner":"executor"}}"#).unwrap();
    let mit_profile = tmp.path().join("mit_dm.json");
    std::fs::write(&mit_profile, mit_configured_rebot_dm_json()).unwrap();

    let client = reqwest::Client::builder()
        .timeout(Duration::from_secs(2))
        .build()
        .unwrap();

    let fetch_owner_fields = |port: u16| {
        let client = client.clone();
        async move {
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                if let Ok(resp) = client
                    .get(format!("http://127.0.0.1:{port}/api/v1/observation"))
                    .send()
                    .await
                {
                    if resp.status().is_success() {
                        let obs: Value = resp.json().await.unwrap();
                        let diag: Value = client
                            .get(format!("http://127.0.0.1:{port}/api/v1/diagnostics"))
                            .send()
                            .await
                            .unwrap()
                            .json()
                            .await
                            .unwrap();
                        let tick: Value = client
                            .get(format!("http://127.0.0.1:{port}/api/v1/diagnostics/tick"))
                            .send()
                            .await
                            .unwrap()
                            .json()
                            .await
                            .unwrap();
                        return (obs, diag, tick);
                    }
                }
                assert!(
                    Instant::now() < deadline,
                    "timed out waiting for HTTP on port {port}"
                );
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        }
    };

    // (a) Omitted owner on mock -> Auto -> executor (auto_qualified).
    {
        let (_child, port, _logs) = spawn_armd_and_wait_port(&["--follower", "mock"], &[], &[]);
        let (obs, diag, tick) = fetch_owner_fields(port).await;
        assert_eq!(obs["effective_owner"], EffectiveOwner::Executor.as_str());
        assert_eq!(obs["owner_reason"], OwnerReason::AutoQualified.as_str());
        assert_eq!(diag["effective_owner"], "executor");
        assert_eq!(diag["owner_reason"], "auto_qualified");
        assert_eq!(tick["owner_mode"], "executor");
        assert_eq!(tick["effective_owner"], "executor");
        assert_eq!(tick["owner_reason"], "auto_qualified");
    }

    // (b) Saved legacy is aliased to executor and the file stays byte-for-byte intact.
    {
        let (_child, port, logs) = spawn_armd_and_wait_port(
            &["--follower", "mock"],
            &[("ARMD_APP_CONFIG", app_cfg_legacy.to_str().unwrap())],
            &[],
        );
        let (obs, diag, tick) = fetch_owner_fields(port).await;
        assert_eq!(obs["effective_owner"], "executor");
        assert_eq!(obs["owner_reason"], "explicit_config");
        assert_eq!(diag["effective_owner"], "executor");
        assert_eq!(diag["owner_reason"], "explicit_config");
        assert_eq!(tick["owner_mode"], "executor");
        assert_eq!(tick["effective_owner"], "executor");
        assert_eq!(tick["owner_reason"], "explicit_config");
        let status: Value = client
            .get(format!("http://127.0.0.1:{port}/api/v1/owner/status"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(status["alias_reason"], "saved_legacy");
        assert_eq!(
            std::fs::read_to_string(&app_cfg_legacy).unwrap(),
            r#"{"arm":{"armd_owner":"legacy"}}"#
        );
        let joined = logs.lock().unwrap().join("\n");
        assert!(
            joined.lines().any(|line| {
                line.contains("WARN")
                    && line.contains(app_cfg_legacy.to_str().unwrap())
                    && line.contains("arm.armd_owner")
            }),
            "{joined}"
        );
    }

    // (c) Env ARMD_RT_OWNER="executor" beats config arm.armd_owner="legacy".
    {
        let (_child, port, _logs) = spawn_armd_and_wait_port(
            &["--follower", "mock"],
            &[
                ("ARMD_APP_CONFIG", app_cfg_legacy.to_str().unwrap()),
                ("ARMD_RT_OWNER", "executor"),
            ],
            &[],
        );
        let (obs, diag, tick) = fetch_owner_fields(port).await;
        assert_eq!(obs["effective_owner"], "executor");
        assert_eq!(obs["owner_reason"], "explicit_env");
        assert_eq!(diag["effective_owner"], "executor");
        assert_eq!(diag["owner_reason"], "explicit_env");
        assert_eq!(tick["effective_owner"], "executor");
        assert_eq!(tick["owner_reason"], "explicit_env");
    }

    // (d) CLI and env legacy win by precedence and then refuse before opening.
    let expected_legacy_refusal = "`--owner legacy` is not available: armd 1.6.3 runs every arm on the real-time executor. Remove `--owner legacy` / unset `ARMD_RT_OWNER`. Nothing was opened or sent to the arm.";
    let missing_can = "no_such_can_legacy";
    for (owner_args, env) in [(vec!["--owner", "legacy"], "executor"), (vec![], "legacy")] {
        let mut args = vec!["--follower", "rebot-dm", "--follower-port", missing_can];
        args.extend(owner_args);
        let error = run_armd_expect_fail(
            &args,
            &[
                ("ARMD_APP_CONFIG", app_cfg_exec.to_str().unwrap()),
                ("ARMD_RT_OWNER", env),
            ],
        );
        assert!(error.contains(expected_legacy_refusal), "{error}");
        assert!(!error.contains(missing_can), "{error}");
    }

    // (e) Auto admits MIT profiles onto the executor.
    {
        let (_child, port, _logs) = spawn_armd_and_wait_port(
            &[
                "--follower",
                "mock",
                "--config",
                mit_profile.to_str().unwrap(),
            ],
            &[],
            &[],
        );
        let (obs, diag, tick) = fetch_owner_fields(port).await;
        assert_eq!(obs["effective_owner"], "executor");
        assert_eq!(obs["owner_reason"], "auto_qualified");
        assert_eq!(diag["effective_owner"], "executor");
        assert_eq!(diag["owner_reason"], "auto_qualified");
        assert_eq!(tick["effective_owner"], "executor");
        assert_eq!(tick["owner_reason"], "auto_qualified");
    }

    // (f) Pending adapters (and unconfigured RS/FS followers) are refused before serial open under explicit selection too.
    let absent_serial = tmp.path().join("missing-serial");
    let pending_followers: &[&str] = if cfg!(target_os = "linux") {
        &["so-arm100"]
    } else {
        &["so-arm100", "fashionstar", "star-arm102"]
    };
    for &follower in pending_followers {
        let args = [
            "--follower",
            follower,
            "--follower-port",
            absent_serial.to_str().unwrap(),
        ];
        for (args, envs) in [
            ([args.as_slice(), &["--owner", "executor"]].concat(), vec![]),
            (args.to_vec(), vec![("ARMD_RT_OWNER", "executor")]),
            (
                args.to_vec(),
                vec![("ARMD_APP_CONFIG", app_cfg_exec.to_str().unwrap())],
            ),
        ] {
            let error = run_armd_expect_fail(&args, &envs);
            assert!(
                error.contains("Nothing was opened or sent to the arm"),
                "{follower}: {error}"
            );
            assert!(
                !error.contains(absent_serial.to_str().unwrap()),
                "{follower}: {error}"
            );
        }
    }
    #[cfg(target_os = "linux")]
    for follower in ["fashionstar", "star-arm102"] {
        let error = run_armd_expect_fail(
            &[
                "--follower",
                follower,
                "--follower-port",
                absent_serial.to_str().unwrap(),
                "--owner",
                "executor",
            ],
            &[],
        );
        assert!(error.contains("--config"), "{follower}: {error}");
        assert!(!error.contains(absent_serial.to_str().unwrap()), "{follower}: {error}");
    }

    // (f2) Invalid saved arm.armd_owner (e.g. typo "legcay") fails closed before opening hardware
    // instead of silently falling through to Auto -> executor.
    let app_cfg_typo = tmp.path().join("app_typo.json");
    std::fs::write(&app_cfg_typo, r#"{"arm":{"armd_owner":"legcay"}}"#).unwrap();
    let err_typo = run_armd_expect_fail(
        &["--follower", "mock"],
        &[("ARMD_APP_CONFIG", app_cfg_typo.to_str().unwrap())],
    );
    assert!(
        err_typo.contains("arm.armd_owner") && err_typo.contains("legcay"),
        "invalid saved arm.armd_owner must fail closed: {err_typo}"
    );

    // (g) Omitted owner on rebot-dm (non-MIT) positively resolves to executor (auto_qualified)
    // before opening the requested CAN port.
    #[cfg(target_os = "linux")]
    {
        let out_dm = run_armd_expect_fail(
            &[
                "--follower",
                "rebot-dm",
                "--follower-port",
                "no_such_can_owner_auto",
            ],
            &[],
        );
        assert!(
            out_dm.contains("Startup owner resolved: effective=executor reason=auto_qualified follower=rebot-dm"),
            "rebot-dm with omitted owner must positively log executor resolution:\n{out_dm}"
        );
        assert!(
            !out_dm.contains("Startup owner auto resolved to legacy"),
            "rebot-dm without MIT must not fall back to legacy under Auto:\n{out_dm}"
        );

        // With MIT profile, omitted owner on rebot-dm also resolves to executor before CAN open.
        let out_dm_mit = run_armd_expect_fail(
            &[
                "--follower",
                "rebot-dm",
                "--config",
                mit_profile.to_str().unwrap(),
                "--follower-port",
                "no_such_can_owner_auto",
            ],
            &[],
        );
        assert!(
            out_dm_mit.contains("Startup owner resolved: effective=executor reason=auto_qualified follower=rebot-dm"),
            "expected executor for the MIT profile on rebot-dm:\n{out_dm_mit}"
        );
    }

    // (h) Omitted owner and opt-in on SO-ARM101 pass preflight on Linux.
    #[cfg(target_os = "linux")]
    {
        let out_so101 = run_armd_expect_fail(
            &[
                "--follower",
                "so-arm101",
                "--config",
                concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json"),
                "--follower-port",
                absent_serial.to_str().unwrap(),
            ],
            &[("ARMD_SUB_RELEASE_MARGIN_MS", "invalid")],
        );
        assert!(
            out_so101.contains("Startup owner resolved: effective=executor reason=auto_qualified follower=so-arm101"),
            "{out_so101}"
        );
        assert!(out_so101.contains("Feetech startup checks active"), "{out_so101}");
        assert!(
            out_so101.contains("ARMD_SUB_RELEASE_MARGIN_MS must be a non-negative integer"),
            "{out_so101}"
        );
    }

    // (i) Forced OWNER_FAILED on mock: GET / and GET /api/v1/owner/status remain 200 OK while
    //     /api/v1/observation and /api/v1/diagnostics return 503 EXECUTOR_UNAVAILABLE.
    {
        let (_child, port, _logs) = spawn_armd_and_wait_port(
            &["--follower", "mock"],
            &[("ARMD_MOCK_TEST_OWNER_MODE", "failed")],
            &[],
        );
        let status_resp = client
            .get(format!("http://127.0.0.1:{port}/api/v1/owner/status"))
            .send()
            .await
            .unwrap();
        assert_eq!(status_resp.status(), 200);
        let owner_st: Value = status_resp.json().await.unwrap();
        assert_eq!(owner_st["effective_owner"], "failed");
        assert_eq!(owner_st["owner_state"], "failed");
        assert_eq!(
            owner_st["owner_reason"],
            "startup_failed_detached_safe_hold"
        );
        assert_eq!(owner_st["is_fallback"], true);
        assert!(!owner_st["legacy_only_routes"]["ws"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v == "/api/v1/action/gripper_calibrate"));

        let index_resp = client
            .get(format!("http://127.0.0.1:{port}/"))
            .send()
            .await
            .unwrap();
        assert_eq!(index_resp.status(), 200);

        for gated in ["/api/v1/observation", "/api/v1/diagnostics"] {
            let r = client
                .get(format!("http://127.0.0.1:{port}{gated}"))
                .send()
                .await
                .unwrap();
            assert_eq!(
                r.status(),
                503,
                "{gated} must return 503 under OWNER_FAILED"
            );
            let body = r.text().await.unwrap();
            assert!(body.contains("EXECUTOR_UNAVAILABLE"), "{gated}: {body}");
        }
    }

    // (j) The synthetic detached fixture reports the failed state without a retained writer.
    {
        let (_child, port, _logs) = spawn_armd_and_wait_port(
            &["--follower", "mock", "--owner", "executor"],
            &[("ARMD_MOCK_TEST_OWNER_MODE", "failed")],
            &[],
        );
        let owner_st: Value = client
            .get(format!("http://127.0.0.1:{port}/api/v1/owner/status"))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        assert_eq!(owner_st["effective_owner"], "failed");
        assert_eq!(owner_st["owner_state"], "failed");
        assert_eq!(
            owner_st["owner_reason"],
            "startup_failed_detached_safe_hold"
        );
        assert_eq!(owner_st["is_fallback"], true);
        assert_eq!(owner_st["detached_safe_hold"], false);
    }

    // (k) ARMD_MOCK_TEST_OWNER_MODE is refused on any non-mock follower.
    let err_non_mock = run_armd_expect_fail(
        &[
            "--follower",
            "rebot-dm",
            "--follower-port",
            "no_such_can_owner_auto",
        ],
        &[("ARMD_MOCK_TEST_OWNER_MODE", "failed")],
    );
    assert!(
        err_non_mock.contains("ARMD_MOCK_TEST_OWNER_MODE") && err_non_mock.contains("mock"),
        "ARMD_MOCK_TEST_OWNER_MODE must refuse non-mock followers: {err_non_mock}"
    );
}

#[test]
fn cockpit_owner_badge_shows_in_expert_and_only_on_fallback_in_simple() {
    let html = include_str!(concat!(env!("OUT_DIR"), "/cockpit/index.html"));
    assert!(html.contains("<button type=\"button\" class=\"sc-status-badge plain\" id=\"owner-badge\" hidden></button>"));
    assert!(html
        .contains("body.ui-simple #owner-badge:not(.is-fallback) { display: none !important; }"));
    assert!(html.contains("function renderOwnerStatus()"));
    for reason in [
        "default",
        "explicit_cli",
        "explicit_env",
        "explicit_config",
        "auto_qualified",
        "auto_fallback_unqualified_follower",
        "auto_fallback_mit_profile",
        "auto_fallback_dof_limit",
        "startup_fallback_to_legacy",
        "startup_failed_detached_safe_hold",
    ] {
        let key = format!("'owner.reason.{reason}'");
        assert!(
            html.matches(&key).count() >= 2,
            "missing bilingual I18N entry for {key} in src/api/index.html"
        );
    }

    // Execute the exact JS helper extracted from index.html when Node is available.
    if Command::new("node")
        .arg("--version")
        .output()
        .is_ok_and(|o| o.status.success())
    {
        let start = html
            .find("function isValidEffectiveOwner(")
            .expect("isValidEffectiveOwner present");
        let end = html[start..]
            .find("i18nHooks.push(renderOwnerStatus);")
            .expect("i18nHooks registration present")
            + start;
        let snippet = &html[start..end];
        let script = format!(
            r#"
let lastToast = null;
const mkEl = () => ({{
  hidden: true, textContent: '', className: '', title: '', attrs: {{}},
  setAttribute(k, v) {{ this.attrs[k] = v; }},
  addEventListener(ev, fn) {{ this['on_' + ev] = fn; }},
  classList: {{ contains(c) {{ return this.className.split(/\s+/).includes(c); }} }},
}});
const badge = mkEl();
badge.classList = {{ contains(c) {{ return badge.className.split(/\s+/).includes(c); }} }};
const banner = mkEl();
const bannerTitle = mkEl();
const bannerSub = mkEl();
const aliasNotice = mkEl();
const adapterNotice = mkEl();
const S = {{ obs: null, ownerDiag: null }};
let liveFlag = true;
const isLive = () => liveFlag;
const $ = (id) => ({{ 'owner-badge': badge, 'owner-banner': banner, 'owner-banner-title': bannerTitle, 'owner-banner-sub': bannerSub, 'owner-alias-notice': aliasNotice, 'owner-adapter-notice': adapterNotice }}[id] || null);
const setText = (el, v) => {{ if (el) el.textContent = v; }};
const setCls = (el, v) => {{ if (el) el.className = v; }};
const toast = (msg, kind) => {{ lastToast = {{ msg, kind }}; }};
const apiCalls = [];
let statusFixture = {{
    effective_owner: 'failed',
    owner_state: 'failed',
    owner_reason: 'startup_failed_detached_safe_hold',
    detached_safe_hold: true,
    safe_hold_reason: 'startup_energized',
    start_state: 'contradictory',
    legacy_only_routes: {{ rest: ['/api/v1/diagnostics/power'], ws: ['/api/v1/action/gripper_calibrate'] }},
}};
const api = async (path) => {{
  apiCalls.push(path);
  return statusFixture;
}};
const dict = {{
  'owner.badge.executor': 'RT',
  'owner.badge.legacy': 'Legacy',
  'owner.badge.fallback': 'Older armd · fallback',
  'owner.badge.failed': 'Owner · failed',
  'owner.badge.transferring': 'Switching',
  'owner.name.executor': 'RT executor',
  'owner.name.legacy': 'Legacy loop',
  'owner.name.failed': 'Owner failed (SAFE-HOLD)',
  'owner.name.transferring': 'Owner transferring',
  'owner.title': 'Control owner: {{owner}} ({{reason}})',
  'owner.reason.default': 'default',
  'owner.reason.auto_qualified': 'auto qualified',
  'owner.reason.explicit_cli': 'explicit cli',
  'owner.reason.auto_fallback_mit_profile': 'older armd: MIT-configured profile used the previous control loop',
  'owner.reason.startup_fallback_to_legacy': 'older armd: RT executor startup failed',
  'owner.reason.startup_failed_detached_safe_hold': 'detached safe hold',
  'owner.banner.failed.title': 'RT executor failed to start (SAFE-HOLD)',
  'owner.hold.detail': 'Cause: {{reason}}. Startup state: {{state}}. SAFE-HOLD fences control commands.',
  'owner.hold.logs': 'Keep the workspace clear and check the armd logs.',
  'owner.hold.startup_energized': 'startup could not confirm that all motors were off',
  'owner.start.contradictory': 'motor feedback incomplete or contradictory',
  'owner.banner.failed.sub_generic': 'Cause: {{reason}}. Restart armd.',
  'owner.legacy_only.generic': 'This feature is unavailable with the current control owner.',
}};
const t = (k, p) => {{
  let s = dict[k] ?? k;
  if (p) for (const [a, b] of Object.entries(p)) s = s.replace('{{' + a + '}}', b);
  return s;
}};
{snippet}
function assert(cond, msg) {{ if (!cond) {{ console.error(msg); process.exit(1); }} }}

(async () => {{
  // 1. Executor auto_qualified: shown in expert, NOT marked is-fallback, banner hidden, LegacyOnly gated.
  S.obs = {{ effective_owner: 'executor', owner_reason: 'auto_qualified' }};
  renderOwnerStatus();
  assert(badge.hidden === false, 'executor badge must be unhidden');
  assert(badge.textContent === 'RT', 'executor text: ' + badge.textContent);
  assert(!badge.className.includes('is-fallback'), 'executor must not be is-fallback');
  assert(badge.attrs['aria-label'] === badge.title, 'aria-label must match title');
  assert(banner.hidden === true, 'normal executor must hide owner banner');
  assert(
    legacyOnlyRouteBlock('/api/v1/action/gripper_calibrate', 'gb.legacy_only') === null,
    'gripper_calibrate must be enabled on executor'
  );
  assert(
    legacyOnlyRouteBlock('/api/v1/action/gripper_zero_check', 'gb.legacy_only') === null,
    'non-LegacyOnly route must not be blocked on executor'
  );

  // Saved legacy renders the executor badge and exposes the deprecation notice.
  const detached = statusFixture;
  statusFixture = {{ effective_owner: 'executor', owner_reason: 'explicit_config', alias_reason: 'saved_legacy' }};
  S.obs = null;
  await loadOwnerDiagnostics();
  assert(badge.hidden === false && badge.textContent === 'RT', 'saved alias uses executor badge');
  assert(!badge.className.includes('is-fallback'), 'saved alias is a normal executor');
  assert(banner.hidden === true, 'saved alias has no failure banner');
  assert(aliasNotice.hidden === false, 'saved alias notice must be visible');
  assert(adapterNotice.hidden === true, 'adapter notice requires reported qualification warning');
  assert(
    legacyOnlyRouteBlock('/api/v1/action/gripper_calibrate', 'gb.legacy_only') === null,
    'gripper_calibrate must be enabled with saved executor alias'
  );

  // 5. Detached SAFE-HOLD failed owner with NO observation (OWNER_FAILED rejects /observation & /diagnostics):
  //    loadOwnerDiagnostics() fetches /api/v1/owner/status and renders failed badge + danger banner.
  S.obs = null;
  S.ownerDiag = null;
  statusFixture = detached;
  statusFixture.startup_notice = 'Motor adapter not tested on hardware; torque state cannot be confirmed';
  apiCalls.length = 0;
  await loadOwnerDiagnostics();
  assert(apiCalls[0] === '/api/v1/owner/status', 'must query /api/v1/owner/status first, got: ' + apiCalls[0]);
  assert(aliasNotice.hidden === true, 'status refresh must clear saved alias notice');
  assert(adapterNotice.hidden === false, 'qualification notice must stay visible during detached SAFE-HOLD');
  assert(badge.hidden === false, 'failed owner via owner/status must be unhidden');
  assert(badge.textContent === 'Owner · failed', 'failed text: ' + badge.textContent);
  assert(badge.className.includes('is-fallback') && badge.className.includes('is-warn'), 'failed classes: ' + badge.className);
  assert(badge.title.includes('detached safe hold'), 'failed title: ' + badge.title);
  assert(banner.hidden === false && banner.className.includes('is-danger'), 'failed banner must be visible danger');
  assert(banner.attrs.role === 'alert', 'failed banner must use role=alert');
  assert(bannerSub.textContent.includes('startup could not confirm that all motors were off') && bannerSub.textContent.includes('motor feedback incomplete or contradictory') && bannerSub.textContent.includes('logs'), 'failed banner must explain cause + next step');
  badge.on_click();
  assert(lastToast && lastToast.kind === 'warn' && lastToast.msg.includes('detached safe hold'), 'click must surface detached reason via toast');

  // 6. Dynamic capability-driven LegacyOnly gating: if armd migrates a route out of legacy_only_routes, gate lifts.
  S.obs = {{ effective_owner: 'executor', owner_reason: 'auto_qualified' }};
  S.ownerDiag = {{ effective_owner: 'executor', owner_reason: 'auto_qualified', legacy_only_routes: {{ rest: [], ws: [] }} }};
  assert(legacyOnlyRouteBlock('/api/v1/action/gripper_calibrate', 'gb.legacy_only') === null, 'gate must lift when route leaves legacy_only_routes');

  // 7. Same-page recovery: cached failed S.ownerDiag must NOT override fresh live observations after restart into executor.
  liveFlag = true;
  S.ownerDiag = {{
    effective_owner: 'failed',
    owner_reason: 'startup_failed_detached_safe_hold',
    detached_safe_hold: true,
    legacy_only_routes: {{ rest: ['/api/v1/diagnostics/power'], ws: ['/api/v1/action/gripper_calibrate'] }},
  }};
  S.obs = {{ effective_owner: 'executor', owner_reason: 'auto_qualified' }};
  renderOwnerStatus();
  assert(banner.hidden === true, 'recovery to live executor must clear stale failed banner');
  assert(badge.textContent === 'RT', 'recovery to live executor badge: ' + badge.textContent);
  S.ownerDiag = {{ effective_owner: 'executor', legacy_only_routes: {{ rest: [], ws: [] }} }};
  assert(legacyOnlyRouteBlock('/api/v1/action/gripper_calibrate', 'gb.legacy_only') === null, 'recovered executor must use its refreshed route catalog');

  // 8. Same-page healthy -> OWNER_FAILED: once telemetry goes offline (liveFlag=false), refreshed failed ownerDiag wins over stale S.obs.
  liveFlag = false;
  S.obs = {{ effective_owner: 'executor', owner_reason: 'auto_qualified' }};
  await loadOwnerDiagnostics();
  assert(banner.hidden === false && banner.className.includes('is-danger'), 'offline stale obs must yield to failed ownerDiag');
  assert(badge.textContent === 'Owner · failed', 'offline failed badge: ' + badge.textContent);
  if (ownerDiagRetryTimer) clearTimeout(ownerDiagRetryTimer);
}})().catch((e) => {{ console.error(e); process.exit(1); }});
"#
        );
        let out = Command::new("node").args(["-e", &script]).output().unwrap();
        assert!(
            out.status.success(),
            "cockpit owner badge JS test failed:\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
}
