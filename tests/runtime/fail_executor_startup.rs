//! `--test-fail-executor-startup`: validation of the flag (binary, before any hardware is
//! opened) and default-off behavior.

use std::process::{Command, Output, Stdio};
use std::time::{Duration, Instant};

/// Runs armd with `args` under a pinned environment, killing it after 20 s; never binds a fixed port.
fn run_armd(args: &[&str]) -> Output {
    run_armd_with_env(args, &[])
}

fn run_armd_with_env(args: &[&str], env: &[(&str, &str)]) -> Output {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_armd"));
    cmd.env_clear();
    if let Some(path) = std::env::var_os("PATH") {
        cmd.env("PATH", path);
    }
    if let Some(ld) = std::env::var_os("LD_LIBRARY_PATH") {
        cmd.env("LD_LIBRARY_PATH", ld);
    }
    // C7 moved operator-PIN provisioning ahead of the transport open; keep it off /userdata so the
    // CAN-open assertions still see the hardware step on hosts without that directory.
    let pin_dir = std::env::temp_dir().join(format!("armd-fail-exec-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&pin_dir);
    cmd.env("ARMD_OPERATOR_PIN_FILE", pin_dir.join("operator.pin"));
    cmd.env("RUST_LOG", "info").envs(env.iter().copied());
    let mut child = cmd
        .args(["--port", "0", "--log-dir", "off", "--blackbox-dir", "off", "--episodes-dir", "off"])
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(20);
    while child.try_wait().unwrap().is_none() {
        if Instant::now() > deadline {
            let _ = child.kill();
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    child.wait_with_output().unwrap()
}

fn text(o: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr))
}

#[test]
fn flag_is_refused_for_followers_other_than_rebot_dm() {
    for follower in ["mock", "sim", "so-arm101"] {
        let o = run_armd(&["--follower", follower, "--test-fail-executor-startup"]);
        assert!(!o.status.success(), "{follower}: {}", text(&o));
        assert!(text(&o).contains("--test-fail-executor-startup is only permitted with '--follower rebot-dm'"), "{follower}: {}", text(&o));
    }
}

#[test]
fn flag_does_not_bypass_explicit_legacy_owner_refusal() {
    let o = run_armd(&["--follower", "rebot-dm", "--follower-port", "can_missing0", "--owner", "legacy", "--test-fail-executor-startup"]);
    let out = text(&o);
    assert!(!o.status.success(), "{out}");
    assert!(
        out.contains("`--owner legacy` is not available: armd 1.6.3 runs every arm on the real-time executor. Remove `--owner legacy` / unset `ARMD_RT_OWNER`. Nothing was opened or sent to the arm."),
        "{out}"
    );
    assert!(!out.contains("can_missing0") && !out.contains("ARMED"), "{out}");
}

fn assert_expected_can_open_error(out: &str, iface: &str) {
    #[cfg(target_os = "linux")]
    assert!(out.contains(iface), "expected missing-CAN failure ({iface}): {out}");
    #[cfg(not(target_os = "linux"))]
    {
        let _ = iface;
        assert!(
            out.contains("rebot-dm requires Linux SocketCAN"),
            "expected platform SocketCAN error: {out}"
        );
    }
}

#[test]
fn flag_is_off_by_default_and_armed_only_by_its_explicit_name() {
    // Without the flag armd on rebot-dm reaches the CAN open check and never logs ARMED.
    let o = run_armd(&["--follower", "rebot-dm", "--follower-port", "can_missing0", "--owner", "executor"]);
    let out = text(&o);
    assert!(!o.status.success(), "{out}");
    assert_expected_can_open_error(&out, "can_missing0");
    assert!(!out.contains("ARMED"), "{out}");
    // a near-miss spelling is an unknown argument
    let o = run_armd(&["--follower", "mock", "--fail-executor-startup"]);
    assert!(!o.status.success());
    assert!(text(&o).contains("Unknown argument: --fail-executor-startup"), "{}", text(&o));
}

#[test]
fn flag_with_rebot_dm_and_executor_owner_passes_validation_and_logs_error_before_hardware() {
    let o = run_armd(&["--follower", "rebot-dm", "--follower-port", "can_missing0", "--owner", "executor", "--test-fail-executor-startup"]);
    let out = text(&o);
    assert!(!o.status.success(), "{out}");
    assert!(!out.contains("is only permitted with") && !out.contains("needs the RT executor as owner"), "{out}");
    assert!(out.contains("--test-fail-executor-startup is ARMED"), "{out}");
    assert!(out.contains("simulated armd-control spawn failure"), "{out}");
    assert!(out.contains("check OS thread limits and retry"), "{out}");
    // The unarmed case reaches StartupDeviceLock::can, whose first operation rejects
    // this interface. The armed case exits before lock acquisition and transport open.
    assert!(!out.contains("can_missing0"), "{out}");
    assert!(!out.contains("requires Linux SocketCAN"), "{out}");
}

#[test]
fn invalid_sub_release_margin_exits_before_hardware_open() {
    let output = run_armd_with_env(
        &["--follower", "rebot-dm", "--follower-port", "can_missing0", "--owner", "executor"],
        &[("ARMD_SUB_RELEASE_MARGIN_MS", "invalid")],
    );
    let out = text(&output);
    assert!(!output.status.success(), "{out}");
    assert!(out.contains("ARMD_SUB_RELEASE_MARGIN_MS must be a non-negative integer"), "{out}");
    assert!(out.contains("unset ARMD_SUB_RELEASE_MARGIN_MS and restart armd"), "{out}");
    assert!(!out.contains("can_missing0"), "{out}");
    assert!(!out.contains("requires Linux SocketCAN"), "{out}");
}

#[test]
fn pending_followers_refuse_before_transport_open() {
    const MISSING_DEVICE: &str = "/nonexistent/armd-c8-serial";
    let followers: &[&str] = if cfg!(target_os = "linux") {
        &["so-arm100"]
    } else {
        &["so-arm100", "fashionstar", "star-arm102"]
    };
    for &follower in followers {
        let output = run_armd(&["--follower", follower, "--follower-port", MISSING_DEVICE]);
        let out = text(&output);
        let expected = if follower.starts_with("so-") {
            format!(
                "Follower `{follower}` cannot start: SO-ARM100/101 support is pending hardware qualification. Nothing was opened or sent to the arm."
            )
        } else {
            format!("Follower `{follower}` requires Linux bounded half-duplex serial I/O. Nothing was opened or sent to the arm.")
        };
        assert_eq!(output.status.code(), Some(2), "{follower}: {out}");
        assert!(out.contains(&expected), "{follower}: {out}");
        assert!(!out.contains(MISSING_DEVICE), "{follower}: {out}");
    }
}

#[test]
#[cfg(target_os = "linux")]
fn feetech_default_and_opt_in_pass_admission_before_transport_open() {
    for (args, env) in [
        (&[
            "--follower", "so-arm101",
            "--config", concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json"),
        ][..], None),
        (&[
            "--follower", "so-arm101", "--feetech-qualification",
            "--config", concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json"),
        ][..], Some("0")),
        (&[
            "--follower", "so-arm100",
            "--config", concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm100.json"),
        ][..], Some("1")),
    ] {
        // The margin check is after both admission checks and before the listener and device.
        let mut vars = vec![("ARMD_SUB_RELEASE_MARGIN_MS", "invalid")];
        vars.extend(env.map(|value| ("ARMD_FEETECH_QUALIFICATION", value)));
        let output = run_armd_with_env(args, &vars);
        let out = text(&output);
        assert!(!output.status.success(), "{out}");
        assert!(out.contains("Feetech startup checks active"), "{out}");
        assert!(out.contains("ARMD_SUB_RELEASE_MARGIN_MS must be a non-negative integer"), "{out}");
    }
}

#[test]
fn feetech_qualification_does_not_activate_feetech_checks_on_fashionstar() {
    let output = run_armd(&["--follower", "fashionstar", "--feetech-qualification"]);
    let out = text(&output);
    assert!(!output.status.success(), "{out}");
    assert!(!out.contains("Feetech startup checks active"), "{out}");
    if cfg!(target_os = "linux") {
        assert!(out.contains("--config"), "{out}");
    } else {
        assert_eq!(output.status.code(), Some(2), "{out}");
    }
}

#[test]
fn driver_independent_preflight_precedes_mount_and_writer_transfer() {
    let source = include_str!("../../src/main.rs");
    let (_, cli_startup) = source.split_once("async fn main()").unwrap();
    let (preflight, coordinator) = cli_startup.split_once(".name(\"armd-startup\".into())").unwrap();
    let (before_admission, _) = preflight.split_once("follower_admission_with_feetech_qualification(").unwrap();
    assert!(
        !before_admission.contains("StartupDeviceLock::")
            && !before_admission.contains("TcpListener::bind(")
            && !before_admission.contains("PrespawnedExecutor::prespawn("),
        "pending followers must exit before listener bind, device lock, or pre-spawn",
    );
    assert!(
        !preflight.contains("SerialTransport::open_default")
            && !preflight.contains("StartupDeviceLock::serial"),
        "startup preflight must finish before the qualification serial opener runs",
    );
    assert!(
        !coordinator.contains("configure_servos("),
        "commissioning must not configure servo EEPROM in the startup coordinator",
    );
    for operation in [
        "startup_sub_release_margin(",
        "resolve_startup_owner_with_feetech_qualification(",
        "follower_admission_with_feetech_qualification(",
        "PrespawnedExecutor::prespawn(",
        "torque_shadow_hub().start_worker()",
        "listener.local_addr()",
        "SignalKind::terminate()",
        "SignalKind::interrupt()",
    ] {
        assert!(preflight.contains(operation), "{operation} must run before mount");
    }
    let (_, mount) = coordinator.split_once("match follower {").unwrap();
    let (_, after_mount) = mount.split_once("if !pending_calib_commit {").unwrap();
    let (before_writer, _) = after_mount.split_once("let started = if mock_owner_test_mode").unwrap();
    assert!(
        !before_writer.contains('?') && !before_writer.contains("return "),
        "mounted driver must reach writer startup before any error can exit main"
    );
    let sim = include_str!("../../src/sim_driver/connect.rs");
    let (socket_setup, accepted) = sim.split_once("connect_state(&socket, dof)?;").unwrap();
    for operation in ["set_read_timeout(", "socket.try_clone()", "receiver.start("] {
        assert!(socket_setup.contains(operation), "{operation} must precede simulator HELLO");
    }
    assert!(!accepted.contains('?'), "an accepted simulator session must reach mount");
    let (_, transfer) = source.split_once("async fn transfer_control_owner(").unwrap();
    let (_, transfer) = transfer.split_once('{').unwrap();
    let (before_transfer, _) = transfer.split_once("supervisor.transfer_to_executor(").unwrap();
    assert!(
        !before_transfer.contains('?') && !before_transfer.contains("return "),
        "executor transfer must accept custody before any startup error can escape"
    );
}
