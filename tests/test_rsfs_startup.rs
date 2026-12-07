//! Startup admission, refusal, driver profile wiring, PTY executor unqualified notice,
//! and `K92rebot-teleop` argv tests for RobStride (`rebot-rs`) and FashionStar
//! (`fashionstar`, `star-arm102`).

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use armd::driver::{ArmDriver, RobStrideArmDriver};
use armd::model::{ArmConfig, OwnerReason};
use armd::protocol::robstride::RobStrideModel;
use armd::rt_core::executor::{executor_admission, resolve_startup_owner, RtOwner};
use armd::transport::MockCanTransport;
use serde_json::Value;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn load_json(rel: &str) -> Value {
    let raw = std::fs::read_to_string(repo_root().join(rel)).expect("read profile json");
    serde_json::from_str(&raw).expect("parse profile json")
}

/// Write a modified profile JSON into `dir`, rewriting any relative `urdf` path to absolute
/// so `ArmConfig::from_profile_file` resolves the URDF from the temp dir.
fn write_profile(dir: &Path, name: &str, mut value: Value) -> PathBuf {
    if let Some(rel) = value.get("urdf").and_then(Value::as_str) {
        if Path::new(rel).is_relative() {
            let abs = repo_root().join("profiles").join(rel);
            value["urdf"] = Value::String(abs.display().to_string());
        }
    }
    let path = dir.join(name);
    std::fs::write(&path, serde_json::to_vec_pretty(&value).unwrap()).unwrap();
    path
}

fn run_armd_expect_fail(args: &[&str], envs: &[(&str, &str)]) -> String {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_armd"));
    cmd.args(args)
        .args([
            "--port",
            "0",
            "--log-dir",
            "off",
            "--blackbox-dir",
            "off",
            "--episodes-dir",
            "off",
            "--no-operator-auth",
        ])
        .env("ARMD_APP_CONFIG", "off")
        .env_remove("PORT")
        .env_remove("ARMD_RT_OWNER")
        .env("RUST_LOG", "info")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    for (k, v) in envs {
        cmd.env(k, v);
    }
    let out = cmd.output().expect("run armd");
    assert!(
        !out.status.success(),
        "expected failure for args={args:?}\nstdout={}\nstderr={}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    )
}

#[test]
fn robstride_startup_refusals_and_admission() {
    let tmp = tempfile::tempdir().unwrap();
    let missing_can = "no_such_rs_can0";

    // 1. Missing --config is refused before opening CAN.
    let err = run_armd_expect_fail(&["--follower", "rebot-rs", "--follower-port", missing_can], &[]);
    assert!(
        err.contains("--config") && err.contains("profiles/rebot_b601_rs.json"),
        "missing --config: {err}"
    );
    assert!(!err.contains(missing_can), "must fail before CAN open: {err}");

    // 2. Missing `robstride` transport section is refused by both owner admission and CLI.
    let mut no_rs = load_json("profiles/rebot_b601_rs.json");
    no_rs.as_object_mut().unwrap().remove("robstride");
    let no_rs_path = write_profile(tmp.path(), "rs_missing_section.json", no_rs);
    let cfg_no_rs = ArmConfig::from_profile_file(&no_rs_path).unwrap();
    let owner_err = resolve_startup_owner(None, None, None, "rebot-rs", &cfg_no_rs).unwrap_err();
    assert!(
        owner_err.contains("robstride") && owner_err.contains("host_id"),
        "owner refusal must name robstride transport fields: {owner_err}"
    );
    let cli_err = run_armd_expect_fail(
        &[
            "--follower",
            "rebot-rs",
            "--follower-port",
            missing_can,
            "--config",
            no_rs_path.to_str().unwrap(),
        ],
        &[],
    );
    assert!(cli_err.contains("robstride"), "{cli_err}");
    assert!(!cli_err.contains(missing_can), "{cli_err}");

    // 3. Missing required field inside `robstride` (host_id, joints, custom limits).
    let mut no_host = load_json("profiles/rebot_b601_rs.json");
    no_host["robstride"].as_object_mut().unwrap().remove("host_id");
    let no_host_path = write_profile(tmp.path(), "rs_no_host.json", no_host);
    let err = run_armd_expect_fail(
        &["--follower", "rebot-rs", "--config", no_host_path.to_str().unwrap()],
        &[],
    );
    assert!(err.contains("host_id"), "missing host_id: {err}");

    let mut no_limits = load_json("profiles/rebot_b601_rs.json");
    no_limits["robstride"]["joints"][0]
        .as_object_mut()
        .unwrap()
        .remove("limits");
    let no_limits_path = write_profile(tmp.path(), "rs_custom_no_limits.json", no_limits);
    let err = run_armd_expect_fail(
        &["--follower", "rebot-rs", "--config", no_limits_path.to_str().unwrap()],
        &[],
    );
    assert!(err.contains("limits"), "custom model missing limits: {err}");

    // 4. Bad IDs (0, 0x80, duplicate, host_id collision) and watchdog restore_enabled=true.
    let mut bad_zero = load_json("profiles/rebot_b601_rs.json");
    bad_zero["robstride"]["joints"][2]["motor_id"] = serde_json::json!(0);
    let bad_zero_path = write_profile(tmp.path(), "rs_id_zero.json", bad_zero);
    let err = run_armd_expect_fail(
        &["--follower", "rebot-rs", "--config", bad_zero_path.to_str().unwrap()],
        &[],
    );
    assert!(err.contains("motor_id"), "id 0: {err}");

    let mut dup_id = load_json("profiles/rebot_b601_rs.json");
    dup_id["robstride"]["joints"][3]["motor_id"] = serde_json::json!(1);
    let dup_id_path = write_profile(tmp.path(), "rs_dup_id.json", dup_id);
    let err = run_armd_expect_fail(
        &["--follower", "rebot-rs", "--config", dup_id_path.to_str().unwrap()],
        &[],
    );
    assert!(err.contains("duplicate motor_id"), "duplicate id: {err}");

    let mut host_collide = load_json("profiles/rebot_b601_rs.json");
    host_collide["robstride"]["host_id"] = serde_json::json!(3);
    let host_collide_path = write_profile(tmp.path(), "rs_host_collide.json", host_collide);
    let err = run_armd_expect_fail(
        &["--follower", "rebot-rs", "--config", host_collide_path.to_str().unwrap()],
        &[],
    );
    assert!(err.contains("host_id"), "host_id collision: {err}");

    let mut wd_on = load_json("profiles/rebot_b601_rs.json");
    wd_on["robstride"]["watchdog"]["restore_enabled"] = serde_json::json!(true);
    let wd_on_path = write_profile(tmp.path(), "rs_wd_on.json", wd_on);
    let err = run_armd_expect_fail(
        &["--follower", "rebot-rs", "--config", wd_on_path.to_str().unwrap()],
        &[],
    );
    assert!(err.contains("restore_enabled"), "watchdog restore_enabled: {err}");

    // 5. Valid custom profile (non-default IDs, host_id, RS01 model) passes owner admission,
    //    CLI preflight (reaching bind check), and constructs a qualified doc_based_unqualified driver.
    let mut custom = load_json("profiles/rebot_b601_rs.json");
    custom["robstride"]["host_id"] = serde_json::json!(0xFC);
    for (idx, motor_id) in [11u8, 12, 13, 14, 15, 16].into_iter().enumerate() {
        custom["robstride"]["joints"][idx]["motor_id"] = serde_json::json!(motor_id);
        custom["robstride"]["joints"][idx]["model"] = serde_json::json!("rs-01");
        custom["robstride"]["joints"][idx]
            .as_object_mut()
            .unwrap()
            .remove("limits");
    }
    let custom_path = write_profile(tmp.path(), "rs_custom_ok.json", custom);
    let mut cfg = ArmConfig::from_profile_file(&custom_path).unwrap();
    cfg.validate().unwrap();
    let owner = resolve_startup_owner(None, None, None, "rebot-rs", &cfg).unwrap();
    assert_eq!(owner.effective, RtOwner::Executor);
    assert_eq!(owner.reason, OwnerReason::AutoQualified);

    let driver = RobStrideArmDriver::from_config(MockCanTransport::new(), cfg.robstride.unwrap())
        .expect("build RobStrideArmDriver from custom profile");
    assert_eq!(driver.motor_ids(), &[11, 12, 13, 14, 15, 16]);
    assert_eq!(driver.host_id(), 0xFC);
    assert_eq!(driver.axis_model(0), Some(RobStrideModel::Rs01));
    assert_eq!(driver.axis_limits(0), RobStrideModel::Rs01.documented_limits());
    assert!(driver.rt_ext().expect("RT adapter").doc_based_unqualified());
    assert_eq!(executor_admission(&driver), Ok(()));

    let preflight_ok = run_armd_expect_fail(
        &[
            "--follower",
            "rebot-rs",
            "--follower-port",
            missing_can,
            "--config",
            custom_path.to_str().unwrap(),
        ],
        &[("ARMD_BIND_HOST", "invalid-before-bind")],
    );
    assert!(
        preflight_ok.contains("effective=executor reason=auto_qualified")
            && preflight_ok.contains("Invalid ARMD_BIND_HOST"),
        "valid RS profile must pass preflight to bind: {preflight_ok}"
    );
    assert!(!preflight_ok.contains(missing_can), "{preflight_ok}");
}

#[test]
#[cfg(target_os = "linux")]
fn fashionstar_startup_refusals_and_admission_both_aliases() {
    let tmp = tempfile::tempdir().unwrap();
    let missing_serial = "/nonexistent/armd-fs-serial";

    for follower in ["fashionstar", "star-arm102"] {
        // 1. Missing --config is refused before opening serial.
        let err = run_armd_expect_fail(
            &["--follower", follower, "--follower-port", missing_serial],
            &[],
        );
        assert!(
            err.contains("--config") && err.contains("profiles/star_arm102.json"),
            "{follower} missing --config: {err}"
        );
        assert!(!err.contains(missing_serial), "{follower}: {err}");

        // 2. Missing `fashionstar` transport section is refused by owner admission and CLI.
        let mut no_fs = load_json("profiles/star_arm102.json");
        no_fs.as_object_mut().unwrap().remove("fashionstar");
        let no_fs_path = write_profile(tmp.path(), &format!("{follower}_no_fs.json"), no_fs);
        let cfg_no_fs = ArmConfig::from_profile_file(&no_fs_path).unwrap();
        let owner_err = resolve_startup_owner(None, None, None, follower, &cfg_no_fs).unwrap_err();
        assert!(
            owner_err.contains("fashionstar") && owner_err.contains("baud_rate"),
            "{follower} owner refusal must name fashionstar transport fields: {owner_err}"
        );
        let cli_err = run_armd_expect_fail(
            &[
                "--follower",
                follower,
                "--follower-port",
                missing_serial,
                "--config",
                no_fs_path.to_str().unwrap(),
            ],
            &[],
        );
        assert!(cli_err.contains("fashionstar"), "{follower}: {cli_err}");
        assert!(!cli_err.contains(missing_serial), "{follower}: {cli_err}");

        // 3. Missing required fields inside `fashionstar`: port, baud_rate, interval_ms, power_limit.
        for field in ["port", "baud_rate", "joints"] {
            let mut missing = load_json("profiles/star_arm102.json");
            missing["fashionstar"].as_object_mut().unwrap().remove(field);
            let p = write_profile(tmp.path(), &format!("{follower}_missing_{field}.json"), missing);
            let err = run_armd_expect_fail(&["--follower", follower, "--config", p.to_str().unwrap()], &[]);
            assert!(err.contains(field), "{follower} missing {field}: {err}");
        }

        let mut empty_port = load_json("profiles/star_arm102.json");
        empty_port["fashionstar"]["port"] = serde_json::json!("  ");
        let empty_port_path = write_profile(tmp.path(), &format!("{follower}_empty_port.json"), empty_port);
        let err = run_armd_expect_fail(
            &[
                "--follower",
                follower,
                "--follower-port",
                "/dev/ttyUSB9",
                "--config",
                empty_port_path.to_str().unwrap(),
            ],
            &[],
        );
        assert!(err.contains("port"), "{follower} empty port: {err}");

        let mut zero_baud = load_json("profiles/star_arm102.json");
        zero_baud["fashionstar"]["baud_rate"] = serde_json::json!(0);
        let zero_baud_path = write_profile(tmp.path(), &format!("{follower}_zero_baud.json"), zero_baud);
        let err = run_armd_expect_fail(
            &["--follower", follower, "--config", zero_baud_path.to_str().unwrap()],
            &[],
        );
        assert!(err.contains("baud_rate"), "{follower} baud 0: {err}");

        let mut zero_interval = load_json("profiles/star_arm102.json");
        zero_interval["fashionstar"]["joints"][0]["interval_ms"] = serde_json::json!(0);
        let zero_interval_path =
            write_profile(tmp.path(), &format!("{follower}_zero_interval.json"), zero_interval);
        let err = run_armd_expect_fail(
            &["--follower", follower, "--config", zero_interval_path.to_str().unwrap()],
            &[],
        );
        assert!(err.contains("interval_ms"), "{follower} interval_ms 0: {err}");

        let mut zero_power = load_json("profiles/star_arm102.json");
        zero_power["fashionstar"]["joints"][0]["power_limit"] = serde_json::json!(0);
        let zero_power_path =
            write_profile(tmp.path(), &format!("{follower}_zero_power.json"), zero_power);
        let err = run_armd_expect_fail(
            &["--follower", follower, "--config", zero_power_path.to_str().unwrap()],
            &[],
        );
        assert!(err.contains("power_limit"), "{follower} power_limit 0: {err}");

        // 4. Bad IDs: broadcast 0xFE and duplicate servo_id.
        let mut broadcast = load_json("profiles/star_arm102.json");
        broadcast["fashionstar"]["joints"][1]["servo_id"] = serde_json::json!(0xFE);
        let broadcast_path = write_profile(tmp.path(), &format!("{follower}_id_fe.json"), broadcast);
        let err = run_armd_expect_fail(
            &["--follower", follower, "--config", broadcast_path.to_str().unwrap()],
            &[],
        );
        assert!(err.contains("servo_id"), "{follower} 0xFE: {err}");

        let mut dup = load_json("profiles/star_arm102.json");
        dup["fashionstar"]["joints"][4]["servo_id"] = serde_json::json!(2);
        let dup_path = write_profile(tmp.path(), &format!("{follower}_dup_id.json"), dup);
        let err = run_armd_expect_fail(
            &["--follower", follower, "--config", dup_path.to_str().unwrap()],
            &[],
        );
        assert!(err.contains("duplicate servo_id"), "{follower} duplicate: {err}");

        // 5. Valid custom profile (non-default IDs/port/baud/interval/power/half_duplex) passes admission and preflight.
        let mut custom = load_json("profiles/star_arm102.json");
        custom["fashionstar"]["port"] = serde_json::json!("/dev/ttyUSB7");
        custom["fashionstar"]["baud_rate"] = serde_json::json!(1_000_000);
        for (idx, id) in [10u8, 11, 12, 13, 14, 15].into_iter().enumerate() {
            custom["fashionstar"]["joints"][idx]["servo_id"] = serde_json::json!(id);
            custom["fashionstar"]["joints"][idx]["interval_ms"] = serde_json::json!(45);
            custom["fashionstar"]["joints"][idx]["power_limit"] = serde_json::json!(750);
            custom["control_mode"][idx]["limits"]["interval_ms"] = serde_json::json!(45);
            custom["control_mode"][idx]["limits"]["power_limit"] = serde_json::json!(750);
        }
        let custom_path = write_profile(tmp.path(), &format!("{follower}_custom_ok.json"), custom);
        let mut cfg = ArmConfig::from_profile_file(&custom_path).unwrap();
        cfg.validate().unwrap();
        let owner = resolve_startup_owner(None, None, None, follower, &cfg).unwrap();
        assert_eq!(owner.effective, RtOwner::Executor);
        assert_eq!(owner.reason, OwnerReason::AutoQualified);

        let preflight_ok = run_armd_expect_fail(
            &["--follower", follower, "--config", custom_path.to_str().unwrap()],
            &[("ARMD_BIND_HOST", "invalid-before-bind")],
        );
        assert!(
            preflight_ok.contains("effective=executor reason=auto_qualified")
                && preflight_ok.contains("Invalid ARMD_BIND_HOST"),
            "{follower} valid profile must pass preflight to bind: {preflight_ok}"
        );
        assert!(!preflight_ok.contains("/dev/ttyUSB7"), "{follower}: {preflight_ok}");
    }
}

#[cfg(target_os = "linux")]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn fashionstar_pty_executor_admission_publishes_unqualified_notice() {
    use armd::api::rest::get_owner_status;
    use armd::driver::FashionStarArmDriver;
    use armd::protocol::fashionstar as wire;
    use armd::rt_core::executor::ExecutorConfig;
    use armd::transport::{SerialTransport, SerialTransportConfig};
    use armd::ArmSupervisor;
    use axum::extract::State;
    use std::ffi::CStr;
    use std::fs::File;
    use std::io::{Read, Write};
    use std::os::fd::FromRawFd;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    // Open a Linux PTY pair acting as a half-duplex FashionStar servo bus.
    let fd = unsafe {
        libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC | libc::O_NONBLOCK)
    };
    assert!(fd >= 0);
    let mut master = unsafe { File::from_raw_fd(fd) };
    assert_eq!(unsafe { libc::grantpt(fd) }, 0);
    assert_eq!(unsafe { libc::unlockpt(fd) }, 0);
    let mut path_buf = [0; 256];
    assert_eq!(
        unsafe { libc::ptsname_r(fd, path_buf.as_mut_ptr(), path_buf.len()) },
        0
    );
    let slave_path = unsafe { CStr::from_ptr(path_buf.as_ptr()) }
        .to_str()
        .unwrap()
        .to_owned();

    let mut cfg = ArmConfig::from_profile_file(repo_root().join("profiles/star_arm102.json")).unwrap();
    cfg.validate().unwrap();
    let fs_cfg = cfg.fashionstar.as_mut().unwrap();
    fs_cfg.port = slave_path.clone();
    fs_cfg.baud_rate = 1_000_000;
    for (idx, id) in [11u8, 12, 13, 14, 15, 16].into_iter().enumerate() {
        fs_cfg.joints[idx].servo_id = id;
        fs_cfg.joints[idx].interval_ms = 35;
        fs_cfg.joints[idx].power_limit = 820;
    }
    fs_cfg.half_duplex.reply_wire_window = Duration::from_millis(8);
    fs_cfg.half_duplex.rx_fifo_drain_allowance = Duration::from_millis(1);
    fs_cfg.half_duplex.device_parser_reset_quiet = Duration::from_millis(4);
    // PTY has zero transceiver turnaround; rt_service_survey immediately issues the next
    // axis query after receiving the previous reply.
    fs_cfg.half_duplex.rx_to_tx_turnaround = Duration::ZERO;
    let validated = fs_cfg.validate().unwrap();

    let serial = SerialTransport::open(SerialTransportConfig {
        port: slave_path,
        baud_rate: 1_000_000,
        timeout: Duration::from_millis(5),
        low_latency_1ms: false,
        rs485_rts_on_send: None,
    })
    .unwrap();
    let driver = FashionStarArmDriver::from_serial_transport(serial, validated).unwrap();
    assert_eq!(driver.servo_ids(), &[11, 12, 13, 14, 15, 16]);
    assert_eq!(driver.baud_rate(), Some(1_000_000));
    assert_eq!(driver.angle_params(0).unwrap().interval_ms, 35);
    assert_eq!(driver.angle_params(0).unwrap().power_limit, 820);
    assert!(driver.rt_ext().expect("RT adapter").doc_based_unqualified());
    assert_eq!(executor_admission(&driver), Ok(()));

    // Responder thread: replies to CMD_QUERY_STATUS (0x1E) and CMD_QUERY_SERVO_ANGLE (0x0A).
    let stop_responder = Arc::new(AtomicBool::new(false));
    let stop_flag = Arc::clone(&stop_responder);
    let responder = std::thread::spawn(move || {
        let mut rx_buf = Vec::new();
        let mut chunk = [0u8; 128];
        while !stop_flag.load(Ordering::Acquire) {
            match master.read(&mut chunk) {
                Ok(n) if n > 0 => {
                    rx_buf.extend_from_slice(&chunk[..n]);
                    loop {
                        match wire::parse_packet(&rx_buf) {
                            Ok((pkt, consumed)) => {
                                rx_buf.drain(..consumed);
                                if pkt.header == wire::FASHIONSTAR_REQUEST_HEADER {
                                    let reply = match pkt.cmd_id {
                                        wire::CMD_QUERY_STATUS => {
                                            // 12000 mV, 31 C, 120 mA, status 0x00
                                            let mut payload = [0u8; 6];
                                            payload[0..2].copy_from_slice(&12000u16.to_le_bytes());
                                            payload[2] = 31;
                                            payload[3..5].copy_from_slice(&120i16.to_le_bytes());
                                            payload[5] = 0;
                                            Some(wire::build_packet_with_header(
                                                wire::FASHIONSTAR_RESPONSE_HEADER,
                                                pkt.id,
                                                wire::CMD_QUERY_STATUS,
                                                &payload,
                                            ))
                                        }
                                        wire::CMD_QUERY_SERVO_ANGLE => {
                                            Some(wire::build_packet_with_header(
                                                wire::FASHIONSTAR_RESPONSE_HEADER,
                                                pkt.id,
                                                wire::CMD_QUERY_SERVO_ANGLE,
                                                &0i16.to_le_bytes(),
                                            ))
                                        }
                                        _ => None,
                                    };
                                    if let Some(frame) = reply {
                                        let _ = master.write_all(&frame);
                                        let _ = master.flush();
                                    }
                                }
                            }
                            Err(wire::FashionStarError::IncompleteFrame { .. }) => break,
                            Err(_) => {
                                if !rx_buf.is_empty() {
                                    rx_buf.remove(0);
                                }
                            }
                        }
                    }
                }
                _ => std::thread::sleep(Duration::from_millis(1)),
            }
        }
    });

    let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(driver)));
    sup.start_dispatcher().unwrap();
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .expect("FashionStar PTY driver must admit into RT executor");
    assert_eq!(sup.owner_mode(), armd::supervisor::OWNER_EXECUTOR);

    let status = get_owner_status(State(Arc::clone(&sup))).await.0;
    assert_eq!(status.start_state, "uncertain_qualified");
    assert_eq!(
        status.startup_notice,
        Some("Motor adapter not tested on hardware; torque state cannot be confirmed")
    );

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
    stop_responder.store(true, Ordering::Release);
    responder.join().unwrap();
}

#[cfg(target_os = "linux")]
#[test]
fn k92_init_script_passes_config_and_port_for_robstride_and_fashionstar() {
    use std::os::unix::fs::PermissionsExt;

    const K92_SRC: &str =
        include_str!("../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");

    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    for sub in [
        "bin",
        "etc/init.d",
        "userdata/local/apps",
        "userdata/rebot-teleop/profile",
        "userdata/rebot-teleop/logs",
        "userdata/rebot-teleop/blackbox",
        "userdata/rebot-teleop/episodes",
        "usr/local/bin",
        "usr/share/rebot-teleop/profile",
        "var/run",
        "var/log",
        "dev",
    ] {
        std::fs::create_dir_all(root.join(sub)).unwrap();
    }
    let write_exec = |p: &Path, body: &str| {
        std::fs::write(p, body).unwrap();
        std::fs::set_permissions(p, std::fs::Permissions::from_mode(0o755)).unwrap();
    };
    let r = root.display().to_string();
    let rebased = K92_SRC
        .replace("/etc/init.d/", &format!("{r}/etc/init.d/"))
        .replace("/userdata/", &format!("{r}/userdata/"))
        .replace("/usr/share/", &format!("{r}/usr/share/"))
        .replace("/usr/bin/", &format!("{r}/usr/bin/"))
        .replace("/usr/local/bin/", &format!("{r}/usr/local/bin/"))
        .replace("/var/run/", &format!("{r}/var/run/"))
        .replace("/var/log/", &format!("{r}/var/log/"))
        .replace("/dev/tty", &format!("{r}/dev/tty"));
    let init_path = root.join("etc/init.d/K92rebot-teleop");
    write_exec(&init_path, &rebased);

    let bin_dir = root.join("bin");
    let pidfile = root.join("var/run/rebot-teleop.pid");
    let daemon = root.join("usr/local/bin/armd");
    let capture_path = root.join("argv.bin");
    write_exec(
        &daemon,
        r#"#!/usr/bin/env python3
import os, signal, sys, time
out = os.environ["ARGV_CAPTURE"]
with open(out + ".tmp", "wb") as f:
    f.write(b"\x00".join(a.encode("utf-8") for a in sys.argv[1:]))
os.replace(out + ".tmp", out)
signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
for _ in range(300):
    time.sleep(0.1)
"#,
    );
    write_exec(
        &bin_dir.join("start-stop-daemon"),
        "#!/bin/sh\npidfile=''\nprog=''\nwhile [ $# -gt 0 ]; do\n  case \"$1\" in\n    -p) pidfile=\"$2\"; shift 2 ;;\n    -a) prog=\"$2\"; shift 2 ;;\n    --) shift; break ;;\n    *) shift ;;\n  esac\ndone\n\"$prog\" \"$@\" </dev/null >/dev/null 2>&1 &\npid=$!\n[ -n \"$pidfile\" ] && printf '%s\\n' \"$pid\" > \"$pidfile\"\nexit 0\n",
    );
    write_exec(
        &bin_dir.join("readlink"),
        &format!(
            "#!/bin/sh\nif [ \"$#\" -eq 1 ] && [ -f '{pf}' ]; then\n  pid=$(cat '{pf}' 2>/dev/null)\n  if [ \"$1\" = \"/proc/$pid/exe\" ]; then printf '%s\\n' '{dm}'; exit 0; fi\nfi\nexec /usr/bin/readlink \"$@\"\n",
            pf = pidfile.display(),
            dm = daemon.display(),
        ),
    );
    write_exec(
        &bin_dir.join("pidof"),
        &format!(
            "#!/bin/sh\nif [ \"$1\" = armd ] && [ -f '{pf}' ]; then\n  pid=$(cat '{pf}' 2>/dev/null)\n  if [ -n \"$pid\" ] && [ -d \"/proc/$pid\" ]; then printf '%s\\n' \"$pid\"; exit 0; fi\nfi\nexit 1\n",
            pf = pidfile.display(),
        ),
    );
    write_exec(
        &bin_dir.join("sleep"),
        "#!/bin/sh\nexec /usr/bin/python3 -c 'import time; time.sleep(0.05)'\n",
    );
    for noop in ["ip", "iw", "ifconfig", "logger", "chrt"] {
        write_exec(&bin_dir.join(noop), "#!/bin/sh\nexit 0\n");
    }

    let config_path = root.join("userdata/local/apps/rebot-teleop.config.json");
    let run_case = |cfg_json: Value, action: &str| -> Vec<String> {
        std::fs::write(&config_path, serde_json::to_vec(&cfg_json).unwrap()).unwrap();
        let _ = std::fs::remove_file(&capture_path);
        let base_path = std::env::var("PATH").unwrap_or_default();
        let out = Command::new("/bin/sh")
            .arg(&init_path)
            .arg(action)
            .env("PATH", format!("{}:{base_path}", bin_dir.display()))
            .env("ARGV_CAPTURE", &capture_path)
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "K92 {action} failed: stdout={} stderr={}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        let deadline = Instant::now() + Duration::from_secs(3);
        while !capture_path.exists() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(10));
        }
        std::fs::read(&capture_path)
            .unwrap()
            .split(|&b| b == 0)
            .map(|s| String::from_utf8(s.to_vec()).unwrap())
            .collect()
    };

    // 1. rebot-rs defaults to kit profile /usr/share/rebot-teleop/profile/rebot_b601_rs.json.
    let rs_default = run_case(
        serde_json::json!({ "arm": { "follower_model": "rebot-rs", "serial_port": "can0" } }),
        "start",
    );
    assert!(rs_default.windows(2).any(|w| w == ["--follower", "rebot-rs"]), "{rs_default:?}");
    assert!(rs_default.windows(2).any(|w| w == ["--follower-port", "can0"]), "{rs_default:?}");
    assert!(
        rs_default.windows(2).any(|w| {
            w[0] == "--config"
                && w[1] == root.join("usr/share/rebot-teleop/profile/rebot_b601_rs.json").display().to_string()
        }),
        "rebot-rs must default to kit profile: {rs_default:?}"
    );

    // 2. fashionstar with default serial_port=can0 omits --follower-port and defaults to star_arm102.json.
    let fs_default = run_case(
        serde_json::json!({ "arm": { "follower_model": "fashionstar", "serial_port": "can0" } }),
        "restart",
    );
    assert!(fs_default.windows(2).any(|w| w == ["--follower", "fashionstar"]), "{fs_default:?}");
    assert!(
        !fs_default.iter().any(|a| a == "--follower-port"),
        "fashionstar must not pass default can0 as --follower-port: {fs_default:?}"
    );
    assert!(
        fs_default.windows(2).any(|w| {
            w[0] == "--config"
                && w[1] == root.join("usr/share/rebot-teleop/profile/star_arm102.json").display().to_string()
        }),
        "fashionstar must default to kit profile: {fs_default:?}"
    );

    // 3. star-arm102 with explicit serial_port and arm.profile override in /userdata.
    let custom_prof = root.join("userdata/rebot-teleop/profile/bench_star.json");
    std::fs::write(&custom_prof, "{}").unwrap();
    let fs_override = run_case(
        serde_json::json!({
            "arm": {
                "follower_model": "star-arm102",
                "serial_port": "/dev/ttyUSB2",
                "profile": "bench_star.json"
            }
        }),
        "restart",
    );
    assert!(fs_override.windows(2).any(|w| w == ["--follower", "star-arm102"]), "{fs_override:?}");
    assert!(
        fs_override
            .windows(2)
            .any(|w| w[0] == "--follower-port" && w[1].ends_with("/dev/ttyUSB2")),
        "explicit serial port must be forwarded: {fs_override:?}"
    );
    assert!(
        fs_override.windows(2).any(|w| w[0] == "--config" && w[1] == custom_prof.display().to_string()),
        "explicit arm.profile must resolve from /userdata/rebot-teleop/profile: {fs_override:?}"
    );

    // Clean up fake armd child.
    let _ = Command::new("/bin/sh")
        .arg(&init_path)
        .arg("stop")
        .env("PATH", format!("{}:{}", bin_dir.display(), std::env::var("PATH").unwrap_or_default()))
        .output();
}
