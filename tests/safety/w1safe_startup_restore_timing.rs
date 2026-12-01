#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t7_restore_runs_on_writer_before_ready_with_bounded_fake_bus_time() {
    let mut upper = Duration::ZERO;
    for case in ["healthy", "rewrite", "timeout", "partial"] {
        let config = ArmConfig::rebot_dm();
        let (bus, clock) = make_clocked_bus();
        let driver = make_dm_driver(bus.clone(), &config);
        let supervisor = Arc::new(ArmSupervisor::new(config.clone()));
        supervisor.try_set_driver(Box::new(driver)).await.unwrap();
        bus.clear_log();
        let writer = Arc::new(std::sync::OnceLock::new());
        bus.with(|state| {
            let writer = Arc::clone(&writer);
            state.on_tx = Some(Arc::new(move || {
                let id = std::thread::current().id();
                assert_eq!(*writer.get_or_init(|| id), id, "restore changed writers");
            }));
            if matches!(case, "healthy" | "timeout") {
                for (motor, expected) in state
                    .motors
                    .iter_mut()
                    .zip(config.expected_timeout_counts.as_ref().unwrap())
                {
                    if let Some(expected) = expected {
                        motor.set_reg_u32(damiao::RID_TIMEOUT, *expected);
                    }
                }
            }
            if case == "timeout" {
                state.motors[0].silent_on_timeout_read = true;
            } else if case == "partial" {
                state.motors[0].silent = true;
            }
        });

        let startup = supervisor.legacy_safe_hold_control();
        startup.request_startup_timeout_restore();
        let before = clock.now();
        let wall = std::time::Instant::now();
        let result = supervisor
            .start_executor(ExecutorConfig::for_tests(ms(1000)))
            .await;
        if case == "partial" {
            assert!(result.is_err());
            assert!(supervisor.has_detached_safe_hold());
            let status =
                armd::api::rest::get_owner_status(axum::extract::State(supervisor.clone()))
                    .await
                    .0;
            assert_eq!(status.start_state, "contradictory");
            assert_eq!(status.safe_hold_reason, Some("startup_energized"));
            assert!(startup.startup_timeout_restore.get().is_none());
            assert!(!bus.tx_log().iter().any(|frame| {
                frame.id == 0x7ff
                    && matches!(frame.data[2], damiao::REG_READ | damiao::REG_WRITE)
                    && frame.data[3] == damiao::RID_TIMEOUT
            }));
            assert_eq!(count_cmd_enables(&bus), 0);
            bus.with(|state| state.motors[0].silent = false);
            assert_eq!(
                supervisor
                    .emergency_process_exit_disable_until(std::time::Instant::now() + ms(3000))
                    .await,
                armd::supervisor::PanicDisableOutcome::Confirmed
            );
            continue;
        }
        let handle = result.unwrap();
        let elapsed = clock.now() - before;
        let wall = wall.elapsed();
        let report = startup
            .startup_timeout_restore
            .get()
            .expect("report before readiness");
        assert_eq!(
            *writer.get().expect("restore sent read probes"),
            handle.executor_thread_id()
        );
        assert_eq!(report.disarmed_confirmed, case != "timeout");
        assert_eq!(report.failed.len(), usize::from(case == "timeout"));
        assert_eq!(report.interrupted, case == "timeout");
        let writes = count_timeout_writes(&bus);
        assert_eq!(writes.len(), if case == "rewrite" { 6 } else { 0 });
        assert!(writes.iter().all(|(motor, _)| *motor < 7));
        assert_eq!(count_cmd_enables(&bus), 0);
        assert!(elapsed < Duration::from_secs(3), "{case}: {elapsed:?}");
        upper = upper.max(elapsed);
        println!(
            "restore {case}: fake bus {elapsed:?}, wall start-to-ready {wall:?}, writes={}",
            writes.len()
        );
        bus.with(|state| state.motors[0].silent = false);
        handle.stop_and_join();
    }
    println!("restore fixture upper bound: {upper:?} fake bus elapsed including final probe");
}
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn damiao_writer_maps_before_survey_restore_and_ready() {
    for case in ["disarmed", "energized", "mapping deadline", "pose without restore"] {
        let stall_mapping = case == "mapping deadline";
        let energized = matches!(case, "energized" | "mapping deadline");
        let restore_requested = case != "pose without restore";
        let config = ArmConfig::rebot_dm();
        let (bus, _) = make_clocked_bus();
        let driver = DamiaoArmDriver::new(
            bus.clone(),
            (1..=7).collect(),
            config.expected_timeout_counts.clone().unwrap(),
        )
        .unwrap()
        .with_joint_limits(b601_limits())
        .unwrap()
        .with_gripper_drive(gripper_drive_from_profile(&config).unwrap())
        .unwrap();

        bus.with(|state| {
            state.motors[0].enabled = energized;
            state.motors[0].q = 0.25;
            state.push_feedback(0);
            if energized {
                // Unsolicited hot feedback precedes the mapping replies. Make
                // the next motor's register reply wait long enough to exercise
                // the legacy watchdog-hold eligibility window.
                state.motors[1].regs.remove(&damiao::RID_TMAX);
            }
        });
        let supervisor = Arc::new(ArmSupervisor::new(config));
        supervisor.try_mount_startup_driver(Box::new(driver)).await.unwrap();
        assert!(bus.tx_log().is_empty(), "mount performed CAN TX");
        let caller = std::thread::current().id();
        let writer = Arc::new(std::sync::OnceLock::new());
        bus.with(|state| {
            assert_eq!(state.rx.len(), 1, "mount drained CAN RX");
            let writer = Arc::clone(&writer);
            let calls = std::sync::atomic::AtomicUsize::new(0);
            state.on_tx = Some(Arc::new(move || {
                if stall_mapping && calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed) == 4 {
                    std::thread::sleep(ms(510));
                }
                let thread = std::thread::current();
                assert_eq!(thread.name(), Some("armd-control"));
                assert_ne!(thread.id(), caller);
                assert_eq!(*writer.get_or_init(|| thread.id()), thread.id());
            }));
        });
        let startup = supervisor.legacy_safe_hold_control();
        if restore_requested {
            startup.request_startup_timeout_restore();
        }
        let period = if stall_mapping { ms(10) } else { ms(1000) };
        let result = supervisor.start_executor(ExecutorConfig::for_tests(period)).await;
        let frames = bus.tx_log();
        let mapping: Vec<_> = (1..=7)
            .flat_map(|id| [damiao::RID_CTRL_MODE, damiao::RID_PMAX, damiao::RID_VMAX, damiao::RID_TMAX]
                .map(|rid| damiao::build_read_register_frame(id, rid)))
            .collect();
        let survey: Vec<_> = (1..=7).map(damiao::build_refresh_frame).collect();
        if stall_mapping {
            let Err(error) = result else { panic!("incomplete mapping reached Ready"); };
            assert!(error.to_string().contains("motor register reads timed out"), "{error}");
            let hold = supervisor.active_safe_hold_control();
            tokio::time::timeout(ms(1000), async {
                while hold.ticks() == 0 {
                    tokio::time::sleep(ms(1)).await;
                }
            }).await.expect("same writer entered SAFE-HOLD");
            let frames = bus.tx_log();
            assert!(frames.starts_with(&mapping[..5]), "{frames:?}");
            assert!(frames[5..].iter().all(|frame| survey.contains(frame)), "{frames:?}");
            let status = armd::api::rest::get_owner_status(axum::extract::State(supervisor.clone())).await.0;
            assert_eq!(status.start_state, "unclassified");
            assert_eq!(status.unheld_axis_mask, 0x7f);
            assert!(startup.startup_timeout_restore.get().is_none());
            assert_eq!(
                supervisor.emergency_process_exit_disable_until(std::time::Instant::now() + ms(3000)).await,
                armd::supervisor::PanicDisableOutcome::Confirmed,
            );
            continue;
        }
        assert!(frames.starts_with(&mapping), "{frames:?}");
        assert!(frames[mapping.len()..].starts_with(&survey), "{frames:?}");

        let timeout_reads = frames.iter().position(|frame| {
            frame.id == 0x7ff && frame.data[2] == damiao::REG_READ && frame.data[3] == damiao::RID_TIMEOUT
        });
        if energized {
            assert!(result.is_err());
            assert!(supervisor.has_detached_safe_hold());
            assert!(timeout_reads.is_none());
            assert!(startup.startup_timeout_restore.get().is_none());
            assert_eq!(
                supervisor.emergency_process_exit_disable_until(std::time::Instant::now() + ms(3000)).await,
                armd::supervisor::PanicDisableOutcome::Confirmed,
            );
        } else {
            let handle = result.expect("writer ready");
            assert_eq!(writer.get(), Some(&handle.executor_thread_id()));
            let observation = handle.observation().expect("initial pose published");
            assert!((observation.positions[0] - 0.25).abs() < 0.002, "{observation:?}");
            assert!((observation.commanded_positions[0] - 0.25).abs() < 0.002, "{observation:?}");
            if restore_requested {
                assert!(timeout_reads.unwrap() >= mapping.len() + survey.len());
                assert!(startup.startup_timeout_restore.get().unwrap().disarmed_confirmed);
            } else {
                assert!(timeout_reads.is_none());
                assert!(startup.startup_timeout_restore.get().is_none());
            }
            handle.stop_and_join();
        }
    }
}
