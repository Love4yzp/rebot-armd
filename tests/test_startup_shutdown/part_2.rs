
/// K92 leaves saved startup owner selection to armd and preserves the caller's environment.
#[cfg(unix)]
#[test]
fn init_parses_armd_owner_and_omits_when_unset() {
    let source = include_str!("../../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");
    assert!(!source.contains("--owner"));
    let parse = init_section(source, "config_shell_vars() {", "\n# 读取 supervisor");
    let launch = init_section(source, "launch_armd() {", "\nstart() {");
    let argv = init_section(source, "    set -- --follower", "\n    if [ $? -ne 0 ]; then");
    let temp = tempfile::tempdir().unwrap();
    let cfg = temp.path().join("config.json");
    let stub = temp.path().join("start-stop-daemon");
    std::fs::write(&stub, "#!/bin/sh\nprintf '%s\\n' \"${ARMD_RT_OWNER-}\" \"$@\"\n").unwrap();
    std::fs::set_permissions(&stub, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
    let path = std::env::join_paths(
        std::iter::once(temp.path().to_owned())
            .chain(std::env::split_paths(&std::env::var_os("PATH").unwrap_or_default())),
    )
    .unwrap();
    let script = format!(
        "{parse}\n{launch}\n\
         PROFILE= PIDFILE=unused DAEMON=armd LOGFILE=/dev/null FOLLOWER_PORT=can_missing0\n\
         PERSIST_LOG_DIR=off BLACKBOX_DIR=off EPISODES_DIR=off\n\
         mkdir() {{ :; }}\n\
         eval \"$(config_shell_vars \"$1\")\"\n\
         {argv}"
    );
    let cases = [
        (r#"{}"#, "", "executor", "auto_qualified"),
        (r#"{"arm":{"armd_owner":"auto"}}"#, "", "executor", "auto_qualified"),
        (r#"{"arm":{"armd_owner":"executor"}}"#, "", "executor", "explicit_config"),
        (r#"{"arm":{"armd_owner":"legacy"}}"#, "", "executor", "explicit_config"),
        (r#"{"armd_owner":"executor"}"#, "", "executor", "explicit_config"),
        (r#"{"armd_owner":"executor","arm":{"armd_owner":"legacy"}}"#, "", "executor", "explicit_config"),
        (r#"{"arm":{"armd_owner":"executor"}}"#, "legacy", "", ""),
        (r#"{"arm":{"armd_owner":"executor"}}"#, "   ", "executor", "explicit_config"),
        (r#"{"arm":{"armd_owner":"legcay"}}"#, "", "", ""),
        (r#"{"arm":{"armd_owner":"Legacy"}}"#, "", "", ""),
    ];
    for (json_body, env_owner, effective, reason) in cases {
        std::fs::write(&cfg, json_body).unwrap();
        let mut shell = Command::new("sh");
        shell
            .args(["-c", &script, "k92-test"])
            .arg(&cfg)
            .env("PATH", &path)
            .env("FOLLOWER_MODEL", "rebot-dm")
            .env("PORT", "8765")
            .env_remove("ARMD_RT_OWNER");
        let mut armd = Command::new(env!("CARGO_BIN_EXE_armd"));
        armd.env_clear().env("PATH", &path);
        if !env_owner.is_empty() {
            shell.env("ARMD_RT_OWNER", env_owner);
            armd.env("ARMD_RT_OWNER", env_owner);
        }
        let out = shell.output().unwrap();
        assert!(out.status.success(), "{json_body}: {}", String::from_utf8_lossy(&out.stderr));
        let capture = String::from_utf8(out.stdout).unwrap();
        let mut tokens = capture.lines();
        assert_eq!(tokens.next(), Some(env_owner));
        let args: Vec<_> = tokens.skip_while(|token| *token != "armd").skip(1).collect();
        assert_eq!(args.first(), Some(&"--follower"), "{capture}");
        assert!(!args.contains(&"--owner"), "{capture}");

        let out = armd
            .args(args)
            .env("ARMD_APP_CONFIG", &cfg)
            .env("ARMD_BIND_HOST", "invalid-before-bind")
            .env("RUST_LOG", "info")
            .output()
            .unwrap();
        assert!(!out.status.success(), "{json_body}");
        let log = format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        if env_owner == "legacy" {
            assert!(log.contains("Remove `--owner legacy` / unset `ARMD_RT_OWNER`"), "{log}");
            assert!(!log.contains("Invalid ARMD_BIND_HOST"), "{log}");
        } else if effective.is_empty() {
            let value: serde_json::Value = serde_json::from_str(json_body).unwrap();
            let owner = value["arm"]["armd_owner"].as_str().unwrap();
            assert!(log.contains(owner), "{log}");
        } else {
            assert!(log.contains(&format!("effective={effective} reason={reason}")), "{log}");
            assert!(log.contains("Invalid ARMD_BIND_HOST"), "{log}");
        }
    }

    // Verify the gallery manifest also advertises `armd_owner` with default `auto`.
    let manifest: serde_json::Value = serde_json::from_str(
        include_str!("../../kits/recamera-b601dm/packaging/rootfs/usr/share/rebot-teleop/rebot-teleop.json"),
    )
    .unwrap();
    let arm_group = manifest["config_schema"]["groups"]
        .as_array()
        .unwrap()
        .iter()
        .find(|g| g["key"] == "arm")
        .unwrap();
    let item = arm_group["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|i| i["key"] == "armd_owner")
        .expect("rebot-teleop.json arm group must declare armd_owner");
    assert_eq!(item["default"], "auto");
    assert_eq!(item["options"], serde_json::json!(["auto", "executor"]));
}

#[cfg(unix)]
#[test]
fn init_stop_keeps_companions_running_when_armd_refuses_stop() {
    let source = include_str!("../../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");
    let start = source.find("stop_video() {").unwrap();
    let end = source.find("\nstatus() {").unwrap();

    // (a) When armd refuses SIGTERM (stays alive past the stop wait), companion processes
    //     (vision, app, rt_settle, ap_guard) MUST NOT be stopped.
    {
        let temp = tempfile::tempdir().unwrap();
        let proc_root = temp.path().join("proc");
        let pidfile = temp.path().join("armd.pid");
        let events = temp.path().join("events");
        std::fs::create_dir_all(proc_root.join("424242")).unwrap();
        std::fs::write(&pidfile, "424242\n").unwrap();
        std::os::unix::fs::symlink("/mock/armd", proc_root.join("424242/exe")).unwrap();
        let functions = source[start..end].replace("/proc/", &format!("{}/", proc_root.display()));
        let script = format!(
            "NAME=test\nDAEMON=/mock/armd\nPIDFILE='{}'\n\
             {functions}\n\
             stop_ap_guard() {{ echo ap_guard >> '{ev}'; }}\n\
             stop_rt_settle() {{ echo rt_settle >> '{ev}'; }}\n\
             stop_app() {{ echo app >> '{ev}'; }}\n\
             stop_vision() {{ echo vision >> '{ev}'; }}\n\
             stop_video() {{ echo video >> '{ev}'; }}\n\
             kill() {{ echo \"kill $*\" >> '{ev}'; }}\n\
             sleep() {{ :; }}\n\
             pidof() {{ echo 424242; }}\n\
             stop\n",
            pidfile.display(),
            ev = events.display(),
        );
        let out = Command::new("sh").args(["-c", &script]).output().unwrap();
        assert!(!out.status.success(), "refused stop must return non-zero");
        let log = std::fs::read_to_string(&events).unwrap();
        assert_eq!(log.trim(), "kill -TERM 424242", "refused stop must not stop companions: {log}");
        assert!(pidfile.exists());
    }

    // (b) When armd exits cleanly on SIGTERM, companion processes ARE stopped after armd exits.
    {
        let temp = tempfile::tempdir().unwrap();
        let proc_root = temp.path().join("proc");
        let pidfile = temp.path().join("armd.pid");
        let events = temp.path().join("events");
        std::fs::create_dir_all(proc_root.join("424242")).unwrap();
        std::fs::write(&pidfile, "424242\n").unwrap();
        std::os::unix::fs::symlink("/mock/armd", proc_root.join("424242/exe")).unwrap();
        let functions = source[start..end].replace("/proc/", &format!("{}/", proc_root.display()));
        let script = format!(
            "NAME=test\nDAEMON=/mock/armd\nPIDFILE='{}'\n\
             {functions}\n\
             stop_ap_guard() {{ echo ap_guard >> '{ev}'; }}\n\
             stop_rt_settle() {{ echo rt_settle >> '{ev}'; }}\n\
             stop_app() {{ echo app >> '{ev}'; }}\n\
             stop_vision() {{ echo vision >> '{ev}'; }}\n\
             stop_video() {{ echo video >> '{ev}'; }}\n\
             kill() {{ echo \"kill $*\" >> '{ev}'; rm -rf '{p}/424242'; }}\n\
             sleep() {{ :; }}\n\
             pidof() {{ return 1; }}\n\
             stop\n",
            pidfile.display(),
            ev = events.display(),
            p = proc_root.display(),
        );
        let out = Command::new("sh").args(["-c", &script]).output().unwrap();
        assert!(out.status.success(), "clean stop must return 0: {}", String::from_utf8_lossy(&out.stdout));
        let log = std::fs::read_to_string(&events).unwrap();
        assert_eq!(
            log.lines().collect::<Vec<_>>(),
            vec!["kill -TERM 424242", "ap_guard", "rt_settle", "app", "vision", "video"],
            "companions must stop only after armd exits"
        );
        assert!(!pidfile.exists());
    }
}

/// Index of the first log line equal to `line` (panics when absent).
#[cfg(unix)]
fn log_line(log: &str, line: &str) -> usize {
    log.lines().position(|l| l == line).unwrap_or_else(|| panic!("no line {line:?} in log:\n{log}"))
}

/// One radio: while wlan0 is associated, the AP starts on wlan0's channel and band (2.4 GHz:
/// hw_mode g, 802.11n, no 802.11ac); without an association it stays on 5 GHz channel 44.
#[cfg(unix)]
#[test]
fn init_ap_follows_the_sta_channel_at_start() {
    let env = ApEnv::new();
    std::fs::write(env.p("sta_channel"), "6").unwrap();
    let out = env.run("start_wifi");
    let conf = env.read("run/hostapd_arm.conf");
    assert!(conf.contains("hw_mode=g\nchannel=6\nieee80211n=1\nwmm_enabled=1\n"), "{conf}");
    assert!(!conf.contains("ieee80211ac"), "{conf}");
    assert!(env.read("calls").contains("ap-guard 2g4 6"), "{}", env.read("calls"));
    assert!(env.read("log").contains("AP follows wlan0: band 2g4 channel 6"), "{}", env.read("log"));
    assert!(out.contains(&format!("hostapd now: {} \n", env.own_pid())), "{out}");

    let env = ApEnv::new();
    std::fs::write(env.p("sta_channel"), "149").unwrap();
    env.run("start_wifi");
    assert!(env.read("run/hostapd_arm.conf").contains("hw_mode=a\nchannel=149\nieee80211n=1\nieee80211ac=1\n"));
    assert!(env.read("calls").contains("ap-guard 5g 149"), "{}", env.read("calls"));

    let env = ApEnv::new();
    env.run("start_wifi");
    assert!(env.read("run/hostapd_arm.conf").contains("hw_mode=a\nchannel=44\n"), "{}", env.read("run/hostapd_arm.conf"));
    assert!(env.read("calls").contains("ap-guard 5g 44"), "{}", env.read("calls"));
}

/// network.ap_channel / ap_band 2g4 pin the channel; a different STA channel only logs a warning.
#[cfg(unix)]
#[test]
fn init_pinned_ap_channel_is_kept_with_a_warning() {
    for (vars, sta, want, guard) in [
        ("AP_CHANNEL=44; ", "6", "hw_mode=a\nchannel=44\n", "ap-guard 5g 44"),
        ("AP_BAND=2g4; ", "36", "hw_mode=g\nchannel=6\n", "ap-guard 2g4 6"),
        ("AP_BAND=2g4; AP_CHANNEL=11; ", "6", "hw_mode=g\nchannel=11\n", "ap-guard 2g4 11"),
    ] {
        let env = ApEnv::new();
        std::fs::write(env.p("sta_channel"), sta).unwrap();
        let out = env.run(&format!("{vars}start_wifi"));
        assert!(env.read("run/hostapd_arm.conf").contains(want), "{vars}: {}", env.read("run/hostapd_arm.conf"));
        assert!(env.read("calls").contains(guard), "{vars}: {}", env.read("calls"));
        assert!(env.read("log").contains(&format!("but wlan0 is associated on channel {sta}")), "{vars}: {}", env.read("log"));
        assert!(out.contains("warning: AP channel"), "{out}");
    }
    // pinned and equal to the STA channel: no warning
    let env = ApEnv::new();
    std::fs::write(env.p("sta_channel"), "44").unwrap();
    env.run("AP_CHANNEL=44; start_wifi");
    assert!(!env.read("log").contains("pinned"), "{}", env.read("log"));
}

/// The default SSID ends in the last 4 hex digits of the wlan1 MAC (else wlan0), upper case; a
/// configured SSID is used unchanged.
#[cfg(unix)]
#[test]
fn init_default_ssid_has_a_per_unit_suffix() {
    let env = ApEnv::new();
    env.run("start_wifi");
    assert!(env.read("run/hostapd_arm.conf").contains("ssid=reCamera-Arm-Teleop-EEFF\n"), "wlan0 MAC");

    let env = ApEnv::new();
    std::fs::create_dir_all(env.p("sys/class/net/wlan1")).unwrap();
    std::fs::write(env.p("sys/class/net/wlan1/address"), "02:11:22:33:4a:0b\n").unwrap();
    env.run("start_wifi");
    assert!(env.read("run/hostapd_arm.conf").contains("ssid=reCamera-Arm-Teleop-4A0B\n"), "{}", env.read("run/hostapd_arm.conf"));

    let env = ApEnv::new();
    env.run("AP_SSID='My Arm'; start_wifi");
    assert!(env.read("run/hostapd_arm.conf").contains("ssid=My Arm\n"), "{}", env.read("run/hostapd_arm.conf"));

    let env = ApEnv::new();
    std::fs::remove_file(env.p("sys/class/net/wlan0/address")).unwrap();
    env.run("start_wifi");
    assert!(env.read("run/hostapd_arm.conf").contains("ssid=reCamera-Arm-Teleop\n"), "no MAC: no suffix");
}

/// After the boot ticks the guard watches wlan0: it moves our hostapd to the STA channel when
/// wlan0 associates and again when it roams, at most once per 30 s; only our hostapd is signalled.
#[cfg(unix)]
#[test]
fn init_ap_guard_follows_the_sta_channel_rate_limited() {
    let env = ApEnv::new();
    let t = env.p("").display().to_string();
    // ticks: 1, 2 boot (2 s each, now 2, 4); 3.. follow (5 s each, now 9, 14, 19, ...)
    std::fs::write(env.p("tick_3"), format!("echo 6 > {t}/sta_channel")).unwrap();
    std::fs::write(env.p("tick_5"), format!("echo 11 > {t}/sta_channel")).unwrap();
    env.process(700, "hostapd -B /etc/other_unrelated.conf");
    std::fs::write(env.p("tick_1"), format!("rm -rf {t}/proc/700")).unwrap();
    let out = env.run("AP_SSID=x; start_own_ap; first=$(cat \"$AP_PIDFILE\"); AP_GUARD_TICKS=2 AP_FOLLOW_MAX=12 ap_guard 5g 44; echo first=$first");
    let log = env.read("log");
    let moves: Vec<&str> = log.lines().filter(|l| l.contains("restarting our hostapd there")).collect();
    assert_eq!(moves.len(), 2, "{log}");
    let to6 = log_line(&log, "AP guard: wlan0 associated on band 2g4 channel 6; restarting our hostapd there (was 5g 44)");
    assert!(log_line(&log, "tick 3") < to6 && to6 < log_line(&log, "tick 4"), "{log}");
    // roam at tick 5 (now 19): rate limited until now >= 39 (tick 9)
    let to11 = log_line(&log, "AP guard: wlan0 associated on band 2g4 channel 11; restarting our hostapd there (was 2g4 6)");
    assert!(log_line(&log, "tick 9") < to11 && to11 < log_line(&log, "tick 10"), "{log}");
    assert!(env.read("run/hostapd_arm.conf").contains("hw_mode=g\nchannel=11\n"));
    let own = env.own_pid();
    assert!(out.contains(&format!("hostapd now: {own} \n")), "exactly one hostapd, ours: {out}");
    assert!(!out.contains(&format!("first={own}\n")), "{out}");
    // only our own hostapd processes were signalled (pids from 1000 on), never pid 700
    for l in env.read("signals").lines() {
        assert!(l.starts_with("-TERM 10"), "{l}");
    }
    assert!(!env.p("run/apguard.pid").exists(), "the guard removes its pidfile when it ends");
}

/// A pinned channel: the guard logs a warning when wlan0 moves elsewhere and leaves the AP.
#[cfg(unix)]
#[test]
fn init_ap_guard_warns_but_keeps_a_pinned_channel() {
    let env = ApEnv::new();
    let t = env.p("").display().to_string();
    std::fs::write(env.p("tick_3"), format!("echo 6 > {t}/sta_channel")).unwrap();
    env.run("AP_CHANNEL=44; start_own_ap; AP_GUARD_TICKS=2 AP_FOLLOW_MAX=4 ap_guard 5g 44");
    let log = env.read("log");
    assert!(log.contains("AP channel 44 is pinned by network.ap_channel/ap_band but wlan0 is associated on channel 6"), "{log}");
    assert!(!log.contains("restarting our hostapd there"), "{log}");
    assert_eq!(env.read("signals"), "", "nothing signalled");
    assert!(env.read("run/hostapd_arm.conf").contains("channel=44\n"));
}

/// The console switch `security.operator_auth` turns the operator PIN off for local debugging only:
/// off (false / "false" / "False" / 0 / "0" / "off") starts armd with --no-operator-auth, no
/// ARMD_OPERATOR_PIN even when a PIN is configured, and one warning on stdout and in syslog.
/// Missing or any other value keeps auth enforced and the PIN in the environment.
/// A caller's exported OPERATOR_PIN / ARMD_OPERATOR_PIN never reaches armd: only the configured PIN,
/// as ARMD_OPERATOR_PIN, and only with auth on. The defaults block drops both before any child
/// (vision, the user program runner, armd) starts, and an exported `pin` never carries the PIN.
#[cfg(unix)]
#[test]
fn init_operator_auth_off_starts_armd_without_operator_auth() {
    let source = include_str!("../../kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop");
    let parse = init_section(source, "config_shell_vars() {", "\n# 读取 supervisor");
    let launch = init_section(source, "launch_armd() {", "\nstart() {");
    let argv = init_section(source, "    set -- --follower", "\n    if [ $? -ne 0 ]; then");
    // the defaults block: a child started from the init shell sees no inherited PIN variable
    let defaults = init_section(source, "\nunset ARMD_OPERATOR_PIN OPERATOR_PIN", "\nTOOL_PATH=");
    let out = Command::new("sh")
        .args(["-c", &format!("{defaults}\nsh -c 'echo \"${{ARMD_OPERATOR_PIN-unset}} ${{OPERATOR_PIN-unset}} ${{OPERATOR_AUTH_OFF-unset}}\"'")])
        .env("ARMD_OPERATOR_PIN", "888888").env("OPERATOR_PIN", "777777").env("OPERATOR_AUTH_OFF", "1")
        .output().unwrap();
    assert_eq!(String::from_utf8_lossy(&out.stdout).trim(), "unset unset unset", "{defaults}");
    let temp = tempfile::tempdir().unwrap();
    let bin = temp.path().join("bin");
    std::fs::create_dir_all(&bin).unwrap();
    let (env_log, args_log, sys_log) = (temp.path().join("env"), temp.path().join("args"), temp.path().join("syslog"));
    for (name, body) in [
        ("start-stop-daemon", format!("#!/bin/sh\necho \"ARMD_OPERATOR_PIN=${{ARMD_OPERATOR_PIN-unset}} OPERATOR_PIN=${{OPERATOR_PIN-unset}} pin=${{pin-unset}}\" > '{}'\nprintf '%s\\n' \"$@\" > '{}'\n", env_log.display(), args_log.display())),
        ("logger", format!("#!/bin/sh\necho \"$*\" >> '{}'\n", sys_log.display())),
    ] {
        let stub = bin.join(name);
        std::fs::write(&stub, body).unwrap();
        std::fs::set_permissions(&stub, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
    }
    let script = format!(
        "{parse}\n{launch}\n\
         PATH='{b}':$PATH\n\
         NAME=rebot-teleop PIDFILE=unused DAEMON=armd LOGFILE=/dev/null FOLLOWER_MODEL=mock PORT=8765\n\
         PERSIST_LOG_DIR=off BLACKBOX_DIR=off EPISODES_DIR=off\n\
         mkdir() {{ :; }}\n\
         resolve_follower_profile() {{ :; }}\n\
         OPERATOR_PIN='' OPERATOR_PIN_INVALID='' OPERATOR_AUTH_OFF=''\n\
         eval \"$(config_shell_vars \"$1\")\"\n\
         echo \"auth_off=$OPERATOR_AUTH_OFF\"\n\
         {argv}",
        b = bin.display()
    );
    let cfg = temp.path().join("config.json");
    let notice = "Operator PIN is off (security.operator_auth); anyone on the network can calibrate, save poses and reset an E-stop. Turn it on before deployment.";
    let off = [r#"false"#, r#""false""#, r#""False""#, r#"0"#, r#""0""#, r#""off""#];
    let on = [None, Some(r#"true"#), Some(r#""on""#), Some(r#"1"#), Some(r#""yes""#), Some(r#""""#)];
    let cases = off.iter().map(|v| (Some(*v), true)).chain(on.iter().map(|v| (*v, false)));
    for (value, is_off) in cases {
        for pin in ["246810", "12ab"] {
            let auth = value.map_or(String::new(), |v| format!(", \"operator_auth\": {v}"));
            std::fs::write(&cfg, format!("{{\"security\": {{\"operator_pin\": \"{pin}\"{auth}}}}}")).unwrap();
            for log in [&env_log, &args_log, &sys_log] {
                let _ = std::fs::remove_file(log);
            }
            let out = Command::new("sh").args(["-c", &script, "k92-test"]).arg(&cfg).env("ARMD_OPERATOR_PIN", "888888").env("OPERATOR_PIN", "777777").env("pin", "555555").output().unwrap();
            let case = format!("{value:?} pin {pin}");
            assert!(out.status.success(), "{case}: {}", String::from_utf8_lossy(&out.stderr));
            let stdout = String::from_utf8_lossy(&out.stdout);
            assert!(stdout.contains(&format!("auth_off={}", if is_off { "1" } else { "" })), "{case}: {stdout}");
            let args = std::fs::read_to_string(&args_log).unwrap();
            assert_eq!(args.lines().any(|a| a == "--no-operator-auth"), is_off, "{case}: {args}");
            assert!(!args.contains("246810") && !args.contains("777777") && !args.contains("888888"), "{case}: PIN on the command line: {args}");
            let env = std::fs::read_to_string(&env_log).unwrap();
            let expect_pin = if is_off || pin != "246810" { "unset" } else { "246810" };
            assert_eq!(env.trim(), format!("ARMD_OPERATOR_PIN={expect_pin} OPERATOR_PIN=unset pin=555555"), "{case}");
            assert_eq!(stdout.contains(notice), is_off, "{case}: {stdout}");
            assert_eq!(stdout.contains("Operator PIN setting ignored"), !is_off && pin == "12ab", "{case}: {stdout}");
            let syslog = std::fs::read_to_string(&sys_log).unwrap_or_default();
            assert_eq!(syslog.trim() == format!("-t rebot-teleop {notice}"), is_off, "{case}: {syslog}");
        }
    }
}
