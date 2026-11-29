
#[tokio::test]
async fn w1safe_b1_t4_delayed_zero_still_reconciles_actual_nonzero() {
    let cfg = single_target_config();
    let (bus, _) = make_clocked_bus();
    bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 500));
    let mut first_read = true;
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        if first_read && is_timeout_frame(frame, 1, damiao::REG_READ) {
            first_read = false;
            bus.with(|s| {
                let mut stale = s.rx.pop_back().unwrap();
                assert_eq!(u32::from_le_bytes(stale.data[4..].try_into().unwrap()), 500);
                stale.data[4..].fill(0);
                s.delayed.push((s.now().unwrap() + ms(2), stale));
            });
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
    bus.clear_log();
    let mut inner = sup.inner().write().await;
    let (report, logs) = with_captured_logs(|| inner.startup_restore_motor_timeout());
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)], "{report:?}");
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 2000);
    assert_eq!(report.written[0].before, Some(0));
    // The real old value is unknowable to the driver because it only received the stale zero.
    assert!(report.overwritten.is_empty(), "only the stale zero was observed");
    assert!(!logs.contains("verified"), "{logs}");
}

#[tokio::test]
async fn w1safe_b1_timeout_changed_after_identity_is_written() {
    let cfg = single_target_config();
    let (bus, _) = make_clocked_bus();
    let mut first_read = true;
    let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
        if first_read && is_timeout_frame(frame, 1, damiao::REG_READ) {
            first_read = false;
            bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 500));
        }
    });
    let sup = ArmSupervisor::new(cfg.clone());
    sup.try_set_driver(Box::new(make_intercept_dm_driver(ibus, &cfg))).await.unwrap();
    bus.clear_log();
    let report = sup.inner().write().await.startup_restore_motor_timeout();
    assert_eq!(count_timeout_writes(&bus), [(1, 2000)], "{report:?}");
    assert_eq!(bus.with(|s| s.motors[0].reg_u32(damiao::RID_TIMEOUT)), 2000);
}

#[test]
fn w1safe_b1_enable_stale_2000_with_ram_zero_and_lost_current_reply_sends_no_energising_frames() {
    assert_stale_timeout_reply_is_discarded(false);
}

#[test]
fn w1safe_b1_enable_exact_50ms_boundary_reply_is_dropped() {
    assert_stale_timeout_reply_is_discarded(true);
}

fn assert_stale_timeout_reply_is_discarded(exact: bool) {
    for reacquire in [false, true] {
        let cfg = single_target_config();
        let (bus, clock) = make_clocked_bus();
        bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 2000));
        let cutoff = Arc::new(std::sync::OnceLock::new());
        let hook_cutoff = cutoff.clone();
        let mut reads = 0;
        let mut stale = None;
        let ibus = InterceptBus::new(bus.clone(), move |frame, bus| {
            if !is_timeout_frame(frame, 1, damiao::REG_READ) {
                return;
            }
            reads += 1;
            bus.with(|s| {
                if reads == 1 {
                    let reply = *s.rx.back().unwrap();
                    stale = Some(reply);
                    if !exact {
                        s.delayed.push((s.now().unwrap() + ms(12), reply));
                    }
                } else {
                    let current = s.rx.pop_back().unwrap();
                    assert_eq!(u32::from_le_bytes(current.data[4..].try_into().unwrap()), 0);
                    if exact {
                        s.push_rx_at(stale.unwrap(), hook_cutoff.get().copied());
                    }
                }
            });
        });
        let mut drv = make_intercept_dm_driver(ibus.clone(), &cfg);
        let identity = drv.commissioning_ext_mut().unwrap().read_motor_identity(&[0]).unwrap();
        assert_eq!(identity[0].timeout_raw, 2000);
        let prior_tx = bus.with(|s| *s.tx_times.last().unwrap()).unwrap();
        bus.with(|s| s.motors[0].set_reg_u32(damiao::RID_TIMEOUT, 0));
        let quiet_start = if reacquire {
            let at = clock.now();
            drv = make_intercept_dm_driver(ibus, &cfg);
            at
        } else {
            prior_tx
        };
        let boundary = quiet_start + ms(50);
        cutoff.set(boundary).unwrap();
        bus.with(|s| {
            s.tx_step = Duration::ZERO;
            s.push_all_feedback();
        });
        bus.clear_log();
        let mut progress = drv.begin_torque(true).unwrap();
        let mut polled_boundary = false;
        let err = (0..200).find_map(|_| {
            assert!(matches!(progress, armd::driver::TorqueProgress::Pending { .. }), "{progress:?}");
            let now = clock.now();
            let next = if exact && now < boundary { (now + ms(1)).min(boundary) } else { now + ms(1) };
            clock.advance(next.duration_since(now));
            let result = drv.poll_torque(clock.now() + ms(10));
            if exact && next == boundary {
                polled_boundary = true;
                assert!(!bus.tx_log().iter().any(|f| is_timeout_frame(f, 1, damiao::REG_READ)));
            }
            match result {
                Ok(p) => { progress = p; None }
                Err(err) => Some(err),
            }
        }).expect("enable did not refuse within 200 ms");
        assert_eq!(polled_boundary, exact);
        assert!(matches!(err, ArmDriverError::TimeoutReadbackMissing { joint: 0, .. }), "{err:?}");
        bus.with(|s| {
            let request = s.tx_log.iter().position(|f| is_timeout_frame(f, 1, damiao::REG_READ)).unwrap();
            assert!(s.tx_times[request].unwrap() > boundary);
            assert!(s.tx_log.iter().all(|f| f.data != damiao::CMD_ENABLE && (f.id < 0x100 || f.id == 0x7FF)));
            assert!(!s.motors[0].enabled);
        });
    }
}
