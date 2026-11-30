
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
    assert_eq!(item["options"], serde_json::json!(["auto", "legacy", "executor"]));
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
