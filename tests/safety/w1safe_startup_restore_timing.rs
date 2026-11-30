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
