
#[test]
fn thermal_trip_and_shutdown_disable_at_raised_pose_without_consulting_rest_pose_decision() {
    // 1. ThermalTrip protective cut: raised pose AND resting_pose = None (so the rest-pose
    // decision would refuse with NoRestingPoseConfigured) -> thermal trip STILL disables all
    // motors and does NOT consult `eval_stopped_torque_off` (`last_stopped_torque_off_refusal`
    // stays None).
    let (mut inner_t, bus_t, _clock_t) = make_driver_rig();
    inner_t.config.resting_pose = None;
    enable_torque_admitted(&mut inner_t).unwrap();
    bus_t.with(|s| {
        s.follow_commands = false;
        s.motors[1].q = 0.45;
        s.motors[0].temperature_c = 90;
        s.push_all_feedback();
    });
    inner_t.tick(0.02);
    assert!(
        matches!(inner_t.safety.state(), SafetyState::Fault(_)),
        "overheating motor must latch ThermalTrip"
    );
    assert_eq!(inner_t.safety.fault_code(), Some(FaultCode::ThermalTrip));
    assert!(!inner_t.is_torqued, "ThermalTrip must disable motors at a raised pose");
    assert!(
        bus_t.with(|s| s.motors.iter().all(|m| !m.enabled)),
        "all motors must be disabled on wire after ThermalTrip at a raised pose"
    );
    assert_eq!(
        inner_t.last_stopped_torque_off_refusal(),
        None,
        "ThermalTrip must NOT consult eval_stopped_torque_off"
    );

    // 2. Signal path (`request_shutdown` for normal SIGTERM / Ctrl-C) with a known-enabled arm
    //    at a raised pose: refuses shutdown (returns false) on both first and repeated signals,
    //    latches EStop, keeps process in control and motors enabled (does NOT drop the arm), and
    //    does NOT consult `eval_stopped_torque_off`.
    let (mut inner_s, bus_s, clock_s) = make_driver_rig();
    inner_s.config.resting_pose = None;
    enable_torque_admitted(&mut inner_s).unwrap();
    bus_s.with(|s| {
        s.follow_commands = false;
        s.motors[1].q = 0.45;
        s.push_all_feedback();
    });
    inner_s.tick(0.02);
    assert!(inner_s.is_torqued);

    bus_s.with(|s| s.tx_log.clear());
    assert!(!inner_s.request_shutdown(), "first SIGTERM/Ctrl-C on known-enabled arm must refuse shutdown");
    assert!(!inner_s.request_shutdown(), "repeated SIGTERM/Ctrl-C on known-enabled arm must still refuse shutdown");
    assert_eq!(*inner_s.safety.state(), SafetyState::EStop);
    assert!(inner_s.is_torqued, "normal signal must keep known-enabled raised arm holding");
    assert!(
        bus_s.with(|s| s.motors.iter().all(|m| m.enabled)),
        "normal signal must not disable known-enabled motors at a raised pose"
    );
    assert!(
        bus_s.with(|s| s.tx_log.iter().all(|f| f.data != armd::protocol::damiao::CMD_DISABLE)),
        "no disable frame sent on normal signal with known-enabled arm"
    );
    assert_eq!(inner_s.last_stopped_torque_off_refusal(), None);

    // 3. Repeated signal teardown when enable state is Unknown and disable_pending is active:
    //    signal path issues the protective disable at the raised pose without consulting Rule A'.
    inner_s.disable_pending = true;
    clock_s.advance(Duration::from_millis(300)); // feedback stale -> driver enable_state == Unknown
    assert!(!inner_s.request_shutdown(), "first signal while Unknown records shutdown_refused_unknown");
    bus_s.with(|s| s.push_all_feedback()); // bus recovers for the repeated-signal teardown disable
    assert!(
        inner_s.request_shutdown(),
        "repeated shutdown signal while state was Unknown must complete protective disable at raised pose"
    );
    assert!(!inner_s.is_torqued);
    assert!(bus_s.with(|s| s.motors.iter().all(|m| !m.enabled)));
    assert_eq!(inner_s.last_stopped_torque_off_refusal(), None);

    // 4. Actual forced process exit / panic path (`attempt_panic_disable`) at a raised pose:
    //    disables motors unconditionally without consulting `eval_stopped_torque_off`.
    let (mut inner_p, bus_p, _clock_p) = make_driver_rig();
    inner_p.config.resting_pose = None;
    enable_torque_admitted(&mut inner_p).unwrap();
    bus_p.with(|s| {
        s.follow_commands = false;
        s.motors[1].q = 0.45;
        s.push_all_feedback();
    });
    inner_p.tick(0.02);
    inner_p.authorize_process_exit_for_test();
    let outcome = inner_p.attempt_panic_disable(Duration::from_secs(1));
    assert_eq!(outcome, armd::supervisor::PanicDisableOutcome::Confirmed);
    assert!(!inner_p.is_torqued, "panic/forced teardown must cut torque at a raised pose");
    assert!(
        bus_p.with(|s| s.motors.iter().all(|m| !m.enabled)),
        "all motors must be disabled on wire after panic/forced teardown at a raised pose"
    );
    assert!(inner_p.request_shutdown(), "shutdown_ready must be true once disabled");
    assert_eq!(
        inner_p.last_stopped_torque_off_refusal(),
        None,
        "panic/forced teardown must NOT consult eval_stopped_torque_off"
    );
}

#[test]
fn stopped_disable_retries_are_bounded_to_1s_and_new_request_requires_new_rest_check() {
    let (mut inner, bus, clock) = make_driver_rig();
    enable_torque_admitted(&mut inner).unwrap();
    inner.apply_stop_policy(StopPolicy::EStopLatch);
    let epoch_before = inner.safety.epoch_id();

    // Authorize a stopped disable at rest (S2: K=3 spaced rest samples) whose TX fails ->
    // sets disable_pending with DisableRequested.
    bus.with(|s| {
        s.follow_commands = false;
    });
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
    }
    bus.with(|s| {
        s.tx_error = true;
        s.push_all_feedback();
    });
    assert!(inner.disable_torque().is_err());
    assert!(inner.disable_pending);
    assert!(matches!(
        inner.active_disable_kind(),
        Some(armd::driver::DisableKind::DisableRequested { .. })
    ));

    // Within the 1 s lifetime, periodic retry (>= 250 ms since last attempt) still tries to complete it.
    // Refresh the empty-queue RX bound + K=3 rest window before crossing 100 ms so feedback stays fresh.
    clock.advance(Duration::from_millis(200));
    inner.last_disable_attempt = Some(Instant::now());
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
    }
    clock.advance(Duration::from_millis(30));
    inner.last_disable_attempt = Some(Instant::now() - Duration::from_millis(300));
    bus.with(|s| {
        s.tx_log.clear();
        s.push_all_feedback();
    });
    inner.tick(0.02);
    assert!(inner.disable_pending, "still pending while TX fails within 1 s lifetime");

    // Once the single 1 s lifetime elapses (checked inside `send`), even with fresh K=3 rest feedback,
    // no disable frames are sent, disable_pending clears, is_torqued and EStop latch + epoch stay intact.
    clock.advance(Duration::from_millis(720));
    inner.last_disable_attempt = Some(Instant::now());
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(10));
        }
        bus.with(|s| s.push_all_feedback());
        inner.tick(0.02);
    }
    clock.advance(Duration::from_millis(25)); // now > 1 s, feedback & rest window fresh
    inner.last_disable_attempt = Some(Instant::now() - Duration::from_millis(300));
    bus.with(|s| {
        s.tx_error = false;
        s.tx_log.clear();
        s.push_all_feedback();
    });
    inner.tick(0.02);
    assert!(!inner.disable_pending, "stopped disable request must end after 1 s lifetime in send");
    assert!(inner.active_disable_kind().is_none());
    assert!(inner.is_torqued);
    assert_eq!(*inner.safety.state(), SafetyState::EStop);
    assert_eq!(inner.safety.epoch_id(), epoch_before);
    assert!(
        bus.with(|s| s.tx_log.iter().all(|f| f.data != armd::protocol::damiao::CMD_DISABLE)),
        "no disable frame may be sent once the 1 s request lifetime has elapsed"
    );

    // Raising the arm and issuing a new disable request must run a fresh rest check and refuse.
    bus.with(|s| {
        s.motors[1].q = 0.35;
        s.push_all_feedback();
    });
    inner.tick(0.02);
    assert!(matches!(
        inner.disable_torque(),
        Err(SafetyError::TorqueOffWouldDrop { joint: Some(ref j), .. }) if j == "joint_2"
    ));
}

#[test]
fn feetech_fault_reset_routes_through_rest_pose_decision_on_both_owners() {
    use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
    use armd::model::{JointLimit, JointState, RestingPosePolicy};
    use std::sync::atomic::AtomicUsize;

    struct ResetDisablesArmDriver {
        pos: f32,
        reset_calls: Arc<AtomicUsize>,
    }
    impl ArmDriver for ResetDisablesArmDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: false,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState { EnableState::Enabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn has_any_joint_enabled(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::from_millis(5))] }
        fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
            out.clear();
            out.push(Some(Duration::from_millis(5)));
        }
        fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
            dof == 1 && max_age >= Duration::from_millis(5)
        }
        fn fresh_joint_positions_into(&self, joints: &[usize], max_age: Duration, out: &mut [f32]) -> bool {
            if joints != [0] || out.is_empty() || max_age < Duration::from_millis(5) {
                return false;
            }
            out[0] = self.pos;
            true
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            Ok(vec![JointState { position: self.pos, velocity: 0.0, torque: 0.0, temperature: 30.0 }])
        }
        fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> { Ok(()) }
        fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> { Ok(()) }
        fn clear_fault_disables_joints(&self) -> Vec<usize> { vec![0] }
        fn clear_fault_disables_arm_joint(&self, arm_dof: usize) -> bool { arm_dof > 0 }
        fn has_hardware_fault(&self) -> bool { true }
        fn check_hardware_status(&self) -> Result<(), ArmDriverError> {
            Err(ArmDriverError::HardwareFault("overload".into()))
        }
        fn clear_fault(&mut self) -> Result<(), ArmDriverError> {
            self.reset_calls.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }
        fn clear_fault_budgeted(&mut self, _deadline: Instant) -> Result<(), ArmDriverError> {
            self.reset_calls.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }
    }

    let make_cfg = || {
        let mut cfg = ArmConfig::default();
        cfg.dof = 1;
        cfg.joint_names = vec!["joint_1".into()];
        cfg.limits = vec![JointLimit::new("joint_1", -3.0, 3.0, 2.0, 5.0)];
        cfg.home_positions = vec![0.0];
        cfg.rest_pose_tolerance_rad = 0.05;
        // Resting-support policy tolerance (0.08 rad) is wider than rest_pose_tolerance_rad (0.05 rad),
        // so at 0.07 rad the resting-support check passes while Rule A' MUST refuse with TORQUE_OFF_WOULD_DROP.
        cfg.resting_pose = Some(RestingPosePolicy {
            positions: Some(vec![0.0]),
            position_tolerances: vec![0.08],
            max_total_deviation: 0.16,
            max_velocity: 0.05,
            joint_max_velocities: vec![],
            support_torque_limits: vec![],
            support_load_limits: vec![],
            feedback_max_age_ms: 100,
        });
        cfg
    };

    // 1. Legacy clear_fault & disable_torque at 0.09 rad (> resting_pose 0.08 rad) -> refused, 0 resets.
    let reset_legacy = Arc::new(AtomicUsize::new(0));
    let mut inner_l = SupervisorInner::new(make_cfg())
        .with_driver(Box::new(ResetDisablesArmDriver { pos: 0.09, reset_calls: Arc::clone(&reset_legacy) }));
    inner_l.is_torqued = true;
    inner_l.measured_positions = vec![0.09];
    inner_l.measured_velocities = vec![0.0];
    inner_l.temperatures = vec![30.0];
    inner_l.safety.trigger_fault_coded(FaultCode::HardwareFault, FaultReason::Other("overload".into()));
    assert!(matches!(inner_l.clear_fault(), Err(SafetyError::ClearFaultRejected(_))), "clear_fault must refuse off-rest");
    assert!(matches!(inner_l.disable_torque(), Err(SafetyError::TorqueOffWouldDrop { joint: Some(ref j), .. }) if j == "joint_1"));
    assert_eq!(reset_legacy.load(Ordering::SeqCst), 0, "no hardware reset/torque-off may be sent");

    // 2. RT executor clear_fault_executor at 0.09 rad (> 0.08 rad) -> refused, 0 resets sent.
    let reset_exec = Arc::new(AtomicUsize::new(0));
    let mut inner_e = SupervisorInner::new(make_cfg())
        .with_driver(Box::new(ResetDisablesArmDriver { pos: 0.09, reset_calls: Arc::clone(&reset_exec) }));
    inner_e.is_torqued = true;
    inner_e.measured_positions = vec![0.09];
    inner_e.measured_velocities = vec![0.0];
    inner_e.temperatures = vec![30.0];
    inner_e.safety.trigger_fault_coded(FaultCode::HardwareFault, FaultReason::Other("overload".into()));
    assert!(matches!(inner_e.clear_fault_executor(Instant::now() + Duration::from_secs(1)), Err(SafetyError::ClearFaultRejected(_))));
    assert_eq!(reset_exec.load(Ordering::SeqCst), 0, "no hardware reset/torque-off may be sent");

    // 3. At 0.07 rad (within resting_pose 0.08 rad tolerance) -> Rule A' allows the reset on both owners.
    let reset_ok = Arc::new(AtomicUsize::new(0));
    let mut inner_ok = SupervisorInner::new(make_cfg())
        .with_driver(Box::new(ResetDisablesArmDriver { pos: 0.07, reset_calls: Arc::clone(&reset_ok) }));
    inner_ok.is_torqued = true;
    inner_ok.measured_positions = vec![0.07];
    inner_ok.measured_velocities = vec![0.0];
    inner_ok.temperatures = vec![30.0];
    inner_ok.safety.trigger_fault_coded(FaultCode::HardwareFault, FaultReason::Other("overload".into()));
    let _ = inner_ok.clear_fault(); // sends reset, asks for fresh post-reset feedback
    assert_eq!(reset_ok.load(Ordering::SeqCst), 1, "reset must be sent when within resting_pose tolerance");
}

#[cfg(unix)]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn real_sigterm_to_armd_subprocess_refuses_while_raised_and_exits_once_disabled() {
    use std::io::{BufRead, BufReader};
    use std::net::{SocketAddr, UdpSocket};
    use std::process::{Child, Command, Stdio};
    use std::sync::atomic::AtomicBool;
    use std::sync::Mutex;

    struct ChildGuard(Option<Child>);
    impl Drop for ChildGuard {
        fn drop(&mut self) {
            if let Some(mut c) = self.0.take() {
                let _ = c.kill();
                let _ = c.wait();
            }
        }
    }

    struct SimPeerState {
        enabled: bool,
        q: [f32; 7],
        ack: u64,
        enable_seq: u64,
        disable_cmds: Vec<u64>,
        enable_cmds: Vec<u64>,
        client: Option<SocketAddr>,
        hello_nonce: Option<u64>,
    }

    async fn run_sigterm_for_owner(rt_owner: &str) {
        let tmp = tempfile::tempdir().unwrap();

        let udp = UdpSocket::bind("127.0.0.1:0").unwrap();
        let sim_addr = udp.local_addr().unwrap();
        udp.set_read_timeout(Some(Duration::from_millis(10))).unwrap();

        let peer_state = Arc::new(Mutex::new(SimPeerState {
            enabled: false,
            q: [0.0; 7],
            ack: 0,
            enable_seq: 0,
            disable_cmds: Vec::new(),
            enable_cmds: Vec::new(),
            client: None,
            hello_nonce: None,
        }));
        let peer_stop = Arc::new(AtomicBool::new(false));
        let peer_thread = {
            let state = Arc::clone(&peer_state);
            let stop = Arc::clone(&peer_stop);
            std::thread::spawn(move || {
                let mut buf = [0u8; 4096];
                let mut seq = 0u64;
                let mut last_tx = Instant::now() - Duration::from_secs(1);
                while !stop.load(Ordering::Relaxed) {
                    if let Ok((n, src)) = udp.recv_from(&mut buf) {
                        if let Ok(cmd) = serde_json::from_slice::<armd::sim_driver::SimCommand>(&buf[..n]) {
                            let mut s = state.lock().unwrap();
                            s.client = Some(src);
                            if cmd.kind == "hello" { s.hello_nonce = Some(cmd.seq); }
                            if cmd.kind == "cmd" && cmd.seq > s.ack && cmd.session == Some(1) && cmd.writer_id == Some(1) {
                                s.ack = cmd.seq;
                                if cmd.enable.is_some() { s.enable_seq = cmd.seq; }
                                match cmd.enable {
                                    Some(true) => {
                                        s.enabled = true;
                                        s.enable_cmds.push(cmd.seq);
                                    }
                                    Some(false) => {
                                        s.enabled = false;
                                        s.disable_cmds.push(cmd.seq);
                                    }
                                    None => {}
                                }
                                seq += 1;
                                let reply = armd::sim_driver::SimState {
                                    v: 2,
                                    kind: "state".into(),
                                    session: 1,
                                    writer_id: 1,
                                    hello_nonce: s.hello_nonce,
                                    seq,
                                    applied_seq: s.ack,
                                    enable_seq: s.enable_seq,
                                    modes: vec![armd::sim_driver::SimMode::PosVel; 7],
                                    mode_seq: vec![0; 7],
                                    enabled: s.enabled,
                                    q: s.q.to_vec(),
                                    dq: vec![0.0; 7],
                                    tau: vec![0.0; 7],
                                    temp: vec![30.0; 7],
                                    loads: None,
                                    t: 0.0,
                                };
                                let bytes = serde_json::to_vec(&reply).unwrap();
                                let _ = udp.send_to(&bytes, src);
                                last_tx = Instant::now();
                            }
                        }
                    }
                    if last_tx.elapsed() >= Duration::from_millis(10) {
                        let s = state.lock().unwrap();
                        if let Some(dst) = s.client {
                            seq += 1;
                            let reply = armd::sim_driver::SimState {
                                v: 2,
                                kind: "state".into(),
                                session: 1,
                                writer_id: 1,
                                hello_nonce: s.hello_nonce,
                                seq,
                                applied_seq: s.ack,
                                enable_seq: s.enable_seq,
                                modes: vec![armd::sim_driver::SimMode::PosVel; 7],
                                mode_seq: vec![0; 7],
                                enabled: s.enabled,
                                q: s.q.to_vec(),
                                dq: vec![0.0; 7],
                                tau: vec![0.0; 7],
                                temp: vec![30.0; 7],
                                loads: None,
                                t: 0.0,
                            };
                            drop(s);
                            let bytes = serde_json::to_vec(&reply).unwrap();
                            let _ = udp.send_to(&bytes, dst);
                            last_tx = Instant::now();
                        }
                    }
                }
            })
        };

        let mut child = Command::new(env!("CARGO_BIN_EXE_armd"))
            .args([
                "--follower",
                "sim",
                "--follower-port",
                &format!("udp://{sim_addr}"),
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
            .env("ARMD_RT_OWNER", rt_owner)
            .env("ARMD_CALIBRATION", tmp.path().join("calibration.json"))
            .env("ARMD_GRASP_SETUP", tmp.path().join("grasp_setup.json"))
            .env("ARMD_KEEPOUT", tmp.path().join("keepout.json"))
            .env("ARMD_POSES", tmp.path().join("poses.json"))
            .env("ARMD_SEQUENCES", tmp.path().join("sequences.json"))
            .env("ARMD_COLLISION", tmp.path().join("collision.json"))
            .env("ARMD_TOOL_COMMISSIONING", tmp.path().join("tool_comm.json"))
            .env("ARMD_GRIPPER_CALIB", tmp.path().join("gripper_calib.json"))
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .expect("spawn armd binary");

        let stdout = child.stdout.take().expect("piped stdout");
        let (port_tx, port_rx) = std::sync::mpsc::channel::<u16>();
        let stdout_drain = std::thread::spawn(move || {
            let reader = BufReader::new(stdout);
            let mut sent = false;
            for line in reader.lines().map_while(Result::ok) {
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
            }
        });

        let mut guard = ChildGuard(Some(child));
        let pid = guard.0.as_ref().unwrap().id() as libc::pid_t;

        let http_port = port_rx
            .recv_timeout(Duration::from_secs(10))
            .expect("armd did not advertise listening port");
        assert!(
            ![18765u16, 18001, 18990].contains(&http_port),
            "ephemeral test port collided with forbidden port {http_port}"
        );
        let http_addr: SocketAddr = format!("127.0.0.1:{http_port}").parse().unwrap();
        let client = reqwest::Client::new();
        let obs_url = format!("http://{http_addr}/api/v1/observation");

        // Wait until armd has fresh feedback from the UDP sim peer.
        let mut ready = false;
        for _ in 0..100 {
            if let Ok(resp) = client.get(&obs_url).send().await {
                if let Ok(v) = resp.json::<serde_json::Value>().await {
                    if v["feedback_valid"] == true && v["enable_state"] == "Disabled" {
                        ready = true;
                        break;
                    }
                }
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        assert!(ready, "armd ({rt_owner}) never became feedback_valid/Disabled");

        // Acquire WS lease and enable torque at rest.
        let (mut ws, generation) = common::controller(http_addr).await;
        let obs0: serde_json::Value = client.get(&obs_url).send().await.unwrap().json().await.unwrap();
        let epoch0 = obs0["epoch_id"].as_u64().unwrap();
        let ack = common::rpc(&mut ws, generation, epoch0, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack["type"], "command_ack", "enable torque failed ({rt_owner}): {ack}");

        // Move arm to a raised pose on the sim peer and wait until armd observes it.
        peer_state.lock().unwrap().q = [0.0, 0.45, -0.35, 0.0, 0.0, 0.0, 0.0];
        let mut raised_observed = false;
        for _ in 0..100 {
            let obs: serde_json::Value = client.get(&obs_url).send().await.unwrap().json().await.unwrap();
            if obs["is_torqued"] == true
                && obs["enable_state"] == "Enabled"
                && obs["positions"][1].as_f64().is_some_and(|p| p > 0.40)
            {
                raised_observed = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(raised_observed, "armd ({rt_owner}) did not observe raised torqued arm");

        // Clear recorded disable commands, then deliver a REAL OS SIGTERM to the armd PID.
        peer_state.lock().unwrap().disable_cmds.clear();
        // SAFETY: `pid` is the live child process owned by `guard`.
        let rc = unsafe { libc::kill(pid, libc::SIGTERM) };
        assert_eq!(rc, 0, "libc::kill(SIGTERM) failed");

        // Wait until armd processes SIGTERM and latches EStop.
        let mut estop_observed = false;
        for _ in 0..100 {
            let obs: serde_json::Value = client.get(&obs_url).send().await.unwrap().json().await.unwrap();
            if obs["safety_state"] == "EStop" {
                estop_observed = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(estop_observed, "armd ({rt_owner}) did not latch EStop upon real SIGTERM");

        // Give the control loop time to run multiple ticks after SIGTERM: process MUST stay alive,
        // keep holding torque, and transmit ZERO disable commands to the sim peer.
        tokio::time::sleep(Duration::from_millis(250)).await;
        assert!(
            guard.0.as_mut().unwrap().try_wait().unwrap().is_none(),
            "armd ({rt_owner}) must NOT exit on SIGTERM while arm is known-enabled and raised"
        );
        {
            let s = peer_state.lock().unwrap();
            assert!(
                s.disable_cmds.is_empty(),
                "real SIGTERM on raised arm ({rt_owner}) must send ZERO disable commands, got {:?}",
                s.disable_cmds
            );
            assert!(s.enabled, "sim motors must remain enabled after refused SIGTERM ({rt_owner})");
        }
        let obs_after: serde_json::Value = client.get(&obs_url).send().await.unwrap().json().await.unwrap();
        assert_eq!(obs_after["safety_state"], "EStop");
        assert_eq!(obs_after["is_torqued"], true);

        // Requested torque-off via WS while raised is STILL refused with TORQUE_OFF_WOULD_DROP
        // and sends ZERO disable commands.
        let epoch_estop = obs_after["epoch_id"].as_u64().unwrap();
        let rej = common::rpc(&mut ws, generation, epoch_estop, "/api/v1/torque", json!({"enable": false})).await;
        assert_eq!(rej["type"], "command_reject", "{rej}");
        assert_eq!(rej["code"], "TORQUE_OFF_WOULD_DROP", "{rej}");
        assert!(peer_state.lock().unwrap().disable_cmds.is_empty());

        // Bring the arm back to the resting pose, disable torque cleanly, then send a second
        // real SIGTERM and confirm armd exits cleanly.
        peer_state.lock().unwrap().q = [0.0; 7];
        let mut rest_observed = false;
        for _ in 0..100 {
            let obs: serde_json::Value = client.get(&obs_url).send().await.unwrap().json().await.unwrap();
            if obs["positions"][1].as_f64().is_some_and(|p| p.abs() < 0.01) {
                rest_observed = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(rest_observed, "armd ({rt_owner}) did not observe arm returning to rest");

        // Refresh WS heartbeat before torque-off at rest so lease stays fresh even under CI load.
        common::send(
            &mut ws,
            json!({"type": "heartbeat", "generation": generation, "epoch_id": epoch_estop}),
        )
        .await;
        let off_ack = common::rpc(&mut ws, generation, epoch_estop, "/api/v1/torque", json!({"enable": false})).await;
        assert_eq!(off_ack["type"], "command_ack", "torque-off at rest failed ({rt_owner}): {off_ack}");
        assert!(
            !peer_state.lock().unwrap().disable_cmds.is_empty(),
            "torque-off at rest must send disable command"
        );

        let mut disabled_observed = false;
        for _ in 0..100 {
            let obs: serde_json::Value = client.get(&obs_url).send().await.unwrap().json().await.unwrap();
            if obs["is_torqued"] == false && obs["enable_state"] == "Disabled" {
                disabled_observed = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(disabled_observed, "armd ({rt_owner}) did not confirm Disabled at rest");

        // Second real SIGTERM now that torque is confirmed off: armd exits cleanly.
        // SAFETY: `pid` is the live child process owned by `guard`.
        let rc2 = unsafe { libc::kill(pid, libc::SIGTERM) };
        assert_eq!(rc2, 0, "second libc::kill(SIGTERM) failed");

        let mut exit_status = None;
        for _ in 0..200 {
            if let Some(st) = guard.0.as_mut().unwrap().try_wait().unwrap() {
                exit_status = Some(st);
                break;
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        let status = exit_status.expect("armd did not exit within 5 s after SIGTERM while Disabled");
        assert!(
            status.success(),
            "armd ({rt_owner}) must exit cleanly after SIGTERM while Disabled, got {status:?}"
        );
        guard.0 = None;
        peer_stop.store(true, Ordering::Relaxed);
        let _ = peer_thread.join();
        let _ = stdout_drain.join();
    }

    run_sigterm_for_owner("executor").await;
}
