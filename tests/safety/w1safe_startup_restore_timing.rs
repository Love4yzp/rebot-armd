#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn t7_restore_runs_on_writer_before_ready_with_bounded_fake_bus_time() {
    let mut upper = Duration::ZERO;
    for case in ["healthy", "rewrite", "timeout"] {
        let config = ArmConfig::rebot_dm();
        let (bus, clock) = make_clocked_bus();
        let driver = make_dm_driver(bus.clone(), &config);
        let supervisor = ArmSupervisor::new(config.clone());
        supervisor.try_set_driver(Box::new(driver)).await.unwrap();
        bus.clear_log();
        let wrong_thread = Arc::new(std::sync::atomic::AtomicBool::new(false));
        bus.with(|state| {
            let wrong_thread = Arc::clone(&wrong_thread);
            state.on_tx = Some(Arc::new(move || {
                if std::thread::current().name() != Some("armd-control") {
                    wrong_thread.store(true, std::sync::atomic::Ordering::Relaxed);
                }
            }));
            if case == "healthy" {
                for (motor, expected) in state
                    .motors
                    .iter_mut()
                    .zip(config.expected_timeout_counts.as_ref().unwrap())
                {
                    if let Some(expected) = expected {
                        motor.set_reg_u32(damiao::RID_TIMEOUT, *expected);
                    }
                }
            } else if case == "timeout" {
                state.motors[0].silent = true;
            }
        });

        let startup = supervisor.legacy_safe_hold_control();
        startup.request_startup_timeout_restore();
        let before = clock.now();
        let wall = std::time::Instant::now();
        let handle = supervisor
            .start_executor(ExecutorConfig::for_tests(ms(1000)))
            .await
            .unwrap();
        let elapsed = clock.now() - before;
        let wall = wall.elapsed();
        let report = startup
            .startup_timeout_restore
            .get()
            .expect("report before readiness");
        assert!(!wrong_thread.load(std::sync::atomic::Ordering::Relaxed));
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
        // The timeout fixture suppressed one motor. Restore feedback so ordinary teardown can
        // confirm disarm through the same driver.
        bus.with(|state| state.motors[0].silent = false);
        handle.stop_and_join();
    }
    println!("restore fixture upper bound: {upper:?} fake bus elapsed including final probe");
}
