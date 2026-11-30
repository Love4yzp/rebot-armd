
impl OwnershipAuditDriver {
    fn new(
        enabled: Arc<AtomicBool>,
        disable_calls: Arc<AtomicUsize>,
        drop_thread: Arc<Mutex<Option<(ThreadId, bool)>>>,
    ) -> Self {
        Self {
            dof: 7,
            panic_on_rt_mode: false,
            panic_on_set_estop_gate: Arc::new(AtomicBool::new(false)),
            panic_on_enable_state: Arc::new(AtomicBool::new(false)),
            unsupported_reason: None,
            block_pos_limits_gate: None,
            block_supports_rt_gate: None,
            block_set_estop_gate: None,
            block_rt_mode_gate: None,
            block_enable_state_gate: None,
            block_release_read_gate: None,
            block_disable_gate: None,
            block_drop_gate: None,
            release_reads: Arc::new(AtomicUsize::new(0)),
            startup_threads: None,
            enabled,
            disable_calls,
            drop_thread,
        }
    }
}

armd::memory_rt_ext!(OwnershipAuditDriver);

impl ArmDriver for OwnershipAuditDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            ..DriverCapabilities::default()
        }
    }
    fn position_limits(&self, _joint: usize) -> Option<(f32, f32)> {
        if let Some((armed, gate)) = &self.block_pos_limits_gate {
            if armed.load(Ordering::Acquire) {
                let (lock, cvar) = &**gate;
                let mut released = lock.lock().unwrap();
                while !*released {
                    released = cvar.wait(released).unwrap();
                }
            }
        }
        None
    }
    fn set_rt_mode(&mut self, enabled: bool) {
        if enabled && self.panic_on_rt_mode {
            panic!("injected startup set_rt_mode panic");
        }
        if enabled {
            if let Some(gate) = &self.block_rt_mode_gate {
                let (lock, cvar) = &**gate;
                let mut released = lock.lock().unwrap();
                while !*released {
                    released = cvar.wait(released).unwrap();
                }
            }
        }
    }
    fn set_estop_gate(&mut self, _gate: armd::rt_core::urgent::EstopGate) {
        if self.panic_on_set_estop_gate.load(Ordering::Acquire) {
            panic!("injected startup set_estop_gate panic");
        }
        if let Some((armed, gate)) = &self.block_set_estop_gate {
            if armed.load(Ordering::Acquire) {
                let (lock, cvar) = &**gate;
                let mut released = lock.lock().unwrap();
                while !*released {
                    released = cvar.wait(released).unwrap();
                }
            }
        }
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![
            JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 };
            self.dof
        ])
    }
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        let count = if in_rt_release() {
            self.release_reads.fetch_add(1, Ordering::SeqCst) + 1
        } else {
            0
        };
        if count >= 2 {
            if let Some((_, entered, gate)) = self.block_release_read_gate.as_ref()
                .filter(|(armed, _, _)| armed.load(Ordering::Acquire))
            {
                entered.store(true, Ordering::Release);
                let (lock, cvar) = &**gate;
                let mut released = lock.lock().unwrap();
                while !*released {
                    released = cvar.wait(released).unwrap();
                }
            }
        }
        out.clear();
        out.resize(
            self.dof,
            JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 },
        );
        Ok((self.dof as u16, false))
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.resize(
            self.dof,
            JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 },
        );
        Some(())
    }
    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        deadline: Instant,
        max_rx_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        if let Some(audit) = &self.startup_threads {
            let _ = audit.safe_hold_read.set(thread::current().id());
        }
        self.read_joint_states_budgeted(out, deadline, max_rx_frames)
    }
    fn write_joint_targets(&mut self, _targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        if !enable {
            self.disable_calls.fetch_add(1, Ordering::SeqCst);
        }
        self.enabled.store(enable, Ordering::SeqCst);
        Ok(())
    }
    fn begin_torque_budgeted(
        &mut self,
        enable: bool,
        _max_rx_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        if !enable {
            self.disable_calls.fetch_add(1, Ordering::SeqCst);
            if let Some((entered, gate)) = &self.block_disable_gate {
                entered.store(true, Ordering::Release);
                let (lock, cvar) = &**gate;
                let mut released = lock.lock().unwrap();
                while !*released {
                    released = cvar.wait(released).unwrap();
                }
            }
        }
        self.enabled.store(enable, Ordering::SeqCst);
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        if let Some(gate) = &self.block_supports_rt_gate {
            let (lock, cvar) = &**gate;
            let mut released = lock.lock().unwrap();
            while !*released {
                released = cvar.wait(released).unwrap();
            }
        }
        match self.unsupported_reason {
            Some(r) => Err(r),
            None => Ok(()),
        }
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn is_enabled(&self) -> bool {
        self.enabled.load(Ordering::SeqCst)
    }
    fn enable_state(&self) -> EnableState {
        if let Some(audit) = self.startup_threads.as_ref().filter(|_| on_rt_control_thread()) {
            let _ = audit.disarm_probe.set(thread::current().id());
        }
        if self.panic_on_enable_state.load(Ordering::Acquire) {
            panic!("injected enable_state probe panic");
        }
        if let Some((entered, gate)) = &self.block_enable_state_gate {
            entered.store(true, Ordering::Release);
            let (lock, cvar) = &**gate;
            let mut released = lock.lock().unwrap();
            while !*released {
                released = cvar.wait(released).unwrap();
            }
        }
        if self.enabled.load(Ordering::SeqCst) {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::from_millis(1)); self.dof]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        out.resize(self.dof, Some(Duration::from_millis(1)));
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(Instant::now()); self.dof]
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        vec![1; self.dof]
    }
}

impl Drop for OwnershipAuditDriver {
    fn drop(&mut self) {
        if let Some(gate) = &self.block_drop_gate {
            let (lock, cvar) = &**gate;
            let mut released = lock.lock().unwrap();
            while !*released {
                released = cvar.wait(released).unwrap();
            }
        }
        *self.drop_thread.lock().unwrap() =
            Some((thread::current().id(), on_rt_control_thread()));
    }
}

#[test]
fn single_writer_ownership_across_start_failures_and_shutdown_paths() {
    run_bounded_fixture(Duration::from_secs(20), "ownership-lifecycle", |deadline| {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async move {
            let main_tid = thread::current().id();

            // 1. Recoverable spawn failure (`fail_control_spawn: true`): restores OWNER_LEGACY,
            //    driver returns to DriverSlot::Legacy with shared counter, executor routing is NOT
            //    leaked (`!is_rt_owner`), and legacy stop + tick work cleanly.
            {
                let drop_t = Arc::new(Mutex::new(None));
                let drv = OwnershipAuditDriver::new(
                    Arc::new(AtomicBool::new(false)),
                    Arc::new(AtomicUsize::new(0)),
                    Arc::clone(&drop_t),
                );
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                sup.register_ws_connection(1).await.unwrap();
                let lease_gen = sup.acquire_lease("client-1").await.unwrap();
                let hooks = PersistTestHooks { fail_control_spawn: true, ..Default::default() };
                assert!(sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .is_err());
                assert_eq!(sup.owner_mode(), OWNER_LEGACY);
                assert!(drop_t.lock().unwrap().is_none(), "driver must not drop on recoverable spawn rollback");
                {
                    let mut inner = sup.inner().write().await;
                    assert!(!inner.rt_executor_owned, "recoverable spawn rollback must not leak RT owner routing");
                    assert!(inner.driver.as_ref().is_some_and(DriverSlot::is_legacy));
                    let obs = inner.tick(0.02);
                    assert!(obs.driver_capabilities.enable_feedback);
                }
                let stop_before = sup.stop_generation();
                let stop_out = sup
                    .urgent_stop(armd::rt_core::urgent::UrgentStop {
                        connection: armd::model::HolderLabel::new("client-1"),
                        lease_generation: lease_gen,
                        epoch: Some(sup.estop_epoch()),
                        request_id: 1,
                        request_id_valid: true,
                        body_error: None,
                    })
                    .await
                    .expect("legacy urgent_stop must succeed after recoverable spawn rollback");
                assert!(matches!(stop_out, armd::rt_core::urgent::UrgentStopOutcome::Applied { .. }), "{stop_out:?}");
                assert!(sup.stop_generation() > stop_before, "legacy stop must advance stop_generation after rollback");
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 2. The writer closes a confirmed disarmed driver after recoverable init failure.
            //    If hardware is energized away from rest, the same writer takes live SAFE-HOLD
            //    reads until deliberate ProcessExit, without issuing automatic disables.
            for energized in [false, true] {
                let drop_t = Arc::new(Mutex::new(None));
                let enabled = Arc::new(AtomicBool::new(energized));
                let disables = Arc::new(AtomicUsize::new(0));
                let audit = Arc::new(StartupThreads::default());
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.startup_threads = Some(Arc::clone(&audit));
                let mut config = ArmConfig::rebot_dm();
                // The fixture reports all-zero joint positions. The first joint is outside
                // the configured rest envelope.
                config.resting_pose.as_mut().unwrap().positions =
                    Some(vec![0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
                let sup = Arc::new(ArmSupervisor::new(config).with_driver(Box::new(drv)));
                let hooks = PersistTestHooks { fail_init: Some(true), ..Default::default() };
                let err = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .err()
                    .expect("injected recoverable init must fail");
                let message = err.to_string();
                assert!(message.contains("simulated executor init failure (recoverable)"), "{message}");
                assert!(message.contains("resolve the startup error and restart armd"), "{message}");
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().read().await.driver.is_none());
                assert!(sup.executor_handle().is_none());
                let writer = *audit.disarm_probe.get().expect("writer must query physical disarm");
                assert_ne!(writer, main_tid);
                if energized {
                    wait_until_deadline(deadline, "recoverable startup SAFE-HOLD read", || {
                        sup.is_detached_safe_hold_active() && audit.safe_hold_read.get().is_some()
                    });
                    assert_eq!(audit.safe_hold_read.get(), Some(&writer));
                    assert!(drop_t.lock().unwrap().is_none());
                    assert!(enabled.load(Ordering::SeqCst));
                    assert_eq!(disables.load(Ordering::SeqCst), 0);
                    let outcome = sup
                        .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
                        .await;
                    assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                    assert!(!enabled.load(Ordering::SeqCst));
                } else {
                    assert!(!sup.has_detached_safe_hold());
                    assert!(audit.safe_hold_read.get().is_none());
                    assert_eq!(disables.load(Ordering::SeqCst), 0);
                }
                wait_until_deadline(deadline, "recoverable startup driver closed", || {
                    drop_t.lock().unwrap().is_some()
                });
                assert_eq!(*drop_t.lock().unwrap(), Some((writer, true)));
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 3. Poisoned legacy driver at handover: refused 503 UNSUPPORTED_RT_DRIVER,
            //    OWNER_LEGACY restored, poison state + driver preserved intact.
            {
                let drop_t = Arc::new(Mutex::new(None));
                let drv = OwnershipAuditDriver::new(
                    Arc::new(AtomicBool::new(false)),
                    Arc::new(AtomicUsize::new(0)),
                    Arc::clone(&drop_t),
                );
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                {
                    let inner = sup.inner().write().await;
                    let lock = inner.driver.as_ref().unwrap().as_legacy_lock().unwrap();
                    let _ = thread::scope(|s| {
                        s.spawn(|| {
                            let _g = lock.lock().unwrap();
                            panic!("intentional poison before handover");
                        })
                        .join()
                    });
                }
                let err = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .err()
                    .expect("poisoned driver handover must fail closed");
                assert!(err.to_string().contains("poisoned"), "unexpected error: {err}");
                assert_eq!(sup.owner_mode(), OWNER_LEGACY);
                assert!(drop_t.lock().unwrap().is_none(), "poisoned driver must not drop");
                let inner = sup.inner().read().await;
                let lock = inner.driver.as_ref().unwrap().as_legacy_lock().unwrap();
                assert!(lock.is_poisoned(), "poison state must remain intact after refusal");
            }

            // 4a. Non-recoverable init failure (`fail_init: Some(false)`) when torqued:
            //     under DRV-F1, NEVER disables away from rest; retains exclusive driver in SAFE-HOLD
            //     until explicit ProcessExit disable, transitions to OWNER_FAILED, detached shell has `driver.is_none()`.
            // 4b. Non-recoverable init failure when `is_torqued == false` and `disable_pending == None`
            //     but hardware driver reports `EnableState::Enabled`: same SAFE-HOLD until ProcessExit.
            for supervisor_torqued in [true, false] {
                let enabled = Arc::new(AtomicBool::new(true));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                if supervisor_torqued {
                    let mut inner = sup.inner().write().await;
                    inner.is_torqued = true;
                    inner.safety.set_torque(true).unwrap();
                }
                let hooks = PersistTestHooks { fail_init: Some(false), ..Default::default() };
                assert!(sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .is_err());
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().read().await.driver.is_none(), "detached shell must not retain driver");
                wait_until_deadline(
                    deadline,
                    "non-recoverable init fail entered SAFE-HOLD",
                    || sup.is_detached_safe_hold_active(),
                );
                assert_eq!(
                    disables.load(Ordering::SeqCst),
                    0,
                    "DRV-F1: startup failure away from rest must NEVER disable torque (supervisor_torqued={supervisor_torqued})"
                );
                assert!(enabled.load(Ordering::SeqCst));
                assert!(drop_t.lock().unwrap().is_none(), "SAFE-HOLD must keep driver alive until ProcessExit");
                // Deliberate ProcessExit protective disable reaches the detached SAFE-HOLD writer.
                let outcome = sup
                    .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
                    .await;
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                assert!(disables.load(Ordering::SeqCst) >= 1);
                assert!(!enabled.load(Ordering::SeqCst));
                wait_until_deadline(deadline, "detached SAFE-HOLD dropped driver on ProcessExit", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().expect("driver dropped on control thread");
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 4c. Non-recoverable init failure (`fail_init: Some(false)`) with owner torque flags
            //     clear and a driver that PANICS inside `enable_state()`:
            //     probe panic is caught as unknown enable state -> retains driver in SAFE-HOLD
            //     (0 disables away from rest), OWNER_FAILED, SupervisorLock released, Legacy never gets driver;
            //     deliberate ProcessExit disables and drops on `armd-control`.
            {
                let enabled = Arc::new(AtomicBool::new(true));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let panic_probe = Arc::new(AtomicBool::new(false));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.panic_on_enable_state = Arc::clone(&panic_probe);
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                panic_probe.store(true, Ordering::Release);
                let hooks = PersistTestHooks {
                    fail_init: Some(false),
                    panic_disable_timeout: Some(Duration::from_millis(80)),
                    ..Default::default()
                };
                assert!(sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .is_err());
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().try_write().is_ok(), "SupervisorLock must be released");
                assert!(sup.inner().read().await.driver.is_none(), "Legacy must never receive driver");
                wait_until_deadline(deadline, "panicking enable_state probe entered SAFE-HOLD", || {
                    sup.is_detached_safe_hold_active()
                });
                assert_eq!(disables.load(Ordering::SeqCst), 0, "unknown enable state must not disable away from rest");
                assert!(enabled.load(Ordering::SeqCst));
                let outcome = sup
                    .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
                    .await;
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                assert!(disables.load(Ordering::SeqCst) >= 1);
                assert!(!enabled.load(Ordering::SeqCst));
                wait_until_deadline(deadline, "4c SAFE-HOLD dropped driver on ProcessExit", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().expect("driver dropped on control thread");
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 4d. Non-recoverable init failure (`fail_init: Some(false)`) with owner torque flags
            //     clear and a driver that STALLS inside `enable_state()` past `panic_disable_timeout`,
            //     AND (4e) a driver whose `Drop` stalls past `panic_disable_timeout`:
            //     startup returns Err within bound, OWNER_FAILED, SupervisorLock released, Legacy
            //     never receives driver, and stalled `armd-control` retains sole ownership until unblocked.
            for stall_in_drop in [false, true] {
                let enabled = Arc::new(AtomicBool::new(false));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let entered_probe = Arc::new(AtomicBool::new(false));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                if stall_in_drop {
                    drv.block_drop_gate = Some(Arc::clone(&gate));
                } else {
                    drv.block_enable_state_gate = Some((Arc::clone(&entered_probe), Arc::clone(&gate)));
                }
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                let hooks = PersistTestHooks {
                    fail_init: Some(false),
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    ..Default::default()
                };
                let t0 = Instant::now();
                let res = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await;
                let elapsed = t0.elapsed();
                assert!(res.is_err(), "stalled probe/drop must return Err (stall_in_drop={stall_in_drop})");
                assert!(
                    elapsed < Duration::from_millis(500),
                    "stalled probe/drop must return within bound, took {elapsed:?} (stall_in_drop={stall_in_drop})"
                );
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().try_write().is_ok(), "SupervisorLock must be released");
                assert!(sup.inner().read().await.driver.is_none(), "Legacy must never receive driver");
                if !stall_in_drop {
                    assert!(
                        entered_probe.load(Ordering::Acquire),
                        "driver must have entered enable_state() probe"
                    );
                    assert!(
                        sup.inner().read().await.e_stop_latched.load(Ordering::SeqCst),
                        "stalled enable_state() probe observer must latch E-stop BEFORE publishing timeout"
                    );
                }
                assert!(
                    drop_t.lock().unwrap().is_none(),
                    "stalled control thread must keep sole ownership until unblocked (stall_in_drop={stall_in_drop})"
                );
                {
                    let (lock, cvar) = &*gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "stalled probe/drop thread exited after unblock", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 4f. Normal startup stall inside `set_estop_gate(...)` AND inside `set_rt_mode(true)`
            //     (no `fail_init`): readiness handshake times out within bound, latches E-stop,
            //     commits OWNER_FAILED, releases SupervisorLock, Legacy never receives driver;
            //     once unblocked, late worker NEVER enters release loop, runs bounded disable,
            //     and drops driver on `armd-control`.
            for stall_in_gate in [true, false] {
                let enabled = Arc::new(AtomicBool::new(true));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let armed = Arc::new(AtomicBool::new(false));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                let release_reads = Arc::clone(&drv.release_reads);
                if stall_in_gate {
                    drv.block_set_estop_gate = Some((Arc::clone(&armed), Arc::clone(&gate)));
                } else {
                    drv.block_rt_mode_gate = Some(Arc::clone(&gate));
                }
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                if stall_in_gate {
                    armed.store(true, Ordering::Release);
                }
                {
                    let mut inner = sup.inner().write().await;
                    inner.is_torqued = true;
                    inner.safety.set_torque(true).unwrap();
                }
                let hooks = PersistTestHooks {
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    ..Default::default()
                };
                let t0 = Instant::now();
                let res = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await;
                let elapsed = t0.elapsed();
                assert!(res.is_err(), "normal startup stall must return Err (stall_in_gate={stall_in_gate})");
                assert!(
                    elapsed < Duration::from_millis(500),
                    "normal startup stall must return within bound, took {elapsed:?} (stall_in_gate={stall_in_gate})"
                );
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(
                    sup.inner().read().await.e_stop_latched.load(Ordering::SeqCst),
                    "normal startup timeout must latch E-stop"
                );
                assert!(sup.inner().try_write().is_ok(), "SupervisorLock must be released");
                assert!(sup.inner().read().await.driver.is_none());
                assert!(drop_t.lock().unwrap().is_none(), "stalled worker must retain sole ownership");
                {
                    let (lock, cvar) = &*gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "late startup worker entered SAFE-HOLD after unblock", || {
                    sup.is_detached_safe_hold_active()
                });
                assert_eq!(
                    release_reads.load(Ordering::SeqCst),
                    0,
                    "late startup worker must NEVER enter release loop after timeout"
                );
                assert_eq!(
                    disables.load(Ordering::SeqCst),
                    0,
                    "DRV-F1: late startup timeout-loser must hold in SAFE-HOLD without disabling away from rest"
                );
                assert!(drop_t.lock().unwrap().is_none());
                let outcome = sup
                    .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
                    .await;
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                wait_until_deadline(deadline, "late startup worker dropped driver on ProcessExit", || {
                    drop_t.lock().unwrap().is_some()
                });
                assert!(disables.load(Ordering::SeqCst) >= 1);
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 4g. On-time preflight `supports_rt_executor()` explicit refusal:
            //     returns `503 UNSUPPORTED_RT_DRIVER`, closes the disarmed transport
            //     on the writer, and settles `OWNER_FAILED` without latching E-stop.
            for energized in [false, true] {
                let drop_t = Arc::new(Mutex::new(None));
                let audit = Arc::new(StartupThreads::default());
                let disables = Arc::new(AtomicUsize::new(0));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::new(AtomicBool::new(energized)),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.unsupported_reason = Some("mock unsupported driver");
                drv.startup_threads = Some(Arc::clone(&audit));
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                let err = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .err()
                    .expect("unsupported driver must fail with 503 UNSUPPORTED_RT_DRIVER");
                assert!(
                    matches!(err, armd::ArmError::Rejected { status: 503, ref code, .. } if code == "UNSUPPORTED_RT_DRIVER"),
                    "expected 503 UNSUPPORTED_RT_DRIVER, got {err:?}"
                );
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().read().await.driver.is_none());
                assert_eq!(sup.test_estop_latched(), energized);
                if energized {
                    let hold = sup.active_safe_hold_control();
                    wait_until_deadline(deadline, "unsupported writer retained without periodic I/O", || {
                        hold.ticks() >= 2
                    });
                    assert!(hold.holding_unconfirmed());
                    assert_eq!(hold.unheld_axis_mask(), 0x7f);
                    assert!(audit.safe_hold_read.get().is_none());
                    assert!(drop_t.lock().unwrap().is_none());
                    assert_eq!(disables.load(Ordering::SeqCst), 0);
                    assert_eq!(
                        sup.emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2)).await,
                        PanicDisableOutcome::Confirmed
                    );
                    wait_until_deadline(deadline, "unsupported writer closed after explicit ProcessExit", || {
                        drop_t.lock().unwrap().is_some()
                    });
                }
                let (drop_tid, on_control) = drop_t.lock().unwrap().expect("writer must close the disarmed driver");
                assert_ne!(drop_tid, main_tid);
                assert_eq!(audit.disarm_probe.get(), Some(&drop_tid));
                assert!(on_control);
                assert!(!sup.has_detached_safe_hold());
            }

            // 4h. Preflight stalls in BOTH `position_limits()` AND `supports_rt_executor()` (including
            //     a late `Err` returned AFTER caller timeout!): caller returns Err within bound,
            //     latches E-stop, commits OWNER_FAILED, releases SupervisorLock; late worker NEVER
            //     enters release loop and ALWAYS runs bounded disable before dropping driver.
            for stall_in_supports in [false, true] {
                let enabled = Arc::new(AtomicBool::new(true));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                let release_reads = Arc::clone(&drv.release_reads);
                let pos_armed = Arc::new(AtomicBool::new(false));
                if stall_in_supports {
                    drv.block_supports_rt_gate = Some(Arc::clone(&gate));
                    // Return `Err` AFTER unblocking to prove a late recoverable refusal STILL runs
                    // bounded disable instead of dropping a torqued driver!
                    drv.unsupported_reason = Some("late unsupported after timeout");
                } else {
                    drv.block_pos_limits_gate = Some((Arc::clone(&pos_armed), Arc::clone(&gate)));
                }
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                if !stall_in_supports {
                    // Arm AFTER `with_driver` so only handover preflight triggers the stall.
                    pos_armed.store(true, Ordering::Release);
                }
                {
                    let mut inner = sup.inner().write().await;
                    inner.is_torqued = true;
                    inner.safety.set_torque(true).unwrap();
                }
                let hooks = PersistTestHooks {
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    ..Default::default()
                };
                let t0 = Instant::now();
                let res = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await;
                let elapsed = t0.elapsed();
                assert!(res.is_err(), "stalled preflight must return Err (stall_in_supports={stall_in_supports})");
                assert!(
                    elapsed < Duration::from_millis(500),
                    "stalled preflight must return within bound, took {elapsed:?}"
                );
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().read().await.e_stop_latched.load(Ordering::SeqCst));
                assert!(sup.inner().try_write().is_ok());
                assert!(sup.inner().read().await.driver.is_none());
                assert!(drop_t.lock().unwrap().is_none());
                {
                    let (lock, cvar) = &*gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "late preflight worker entered SAFE-HOLD", || {
                    sup.is_detached_safe_hold_active()
                });
                assert_eq!(release_reads.load(Ordering::SeqCst), 0);
                assert_eq!(
                    disables.load(Ordering::SeqCst),
                    0,
                    "DRV-F1: late preflight worker must retain energized driver in SAFE-HOLD (stall_in_supports={stall_in_supports})"
                );
                assert!(enabled.load(Ordering::SeqCst));
                let outcome = sup
                    .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
                    .await;
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                wait_until_deadline(deadline, "late preflight worker disabled and dropped driver on ProcessExit", || {
                    drop_t.lock().unwrap().is_some()
                });
                assert!(disables.load(Ordering::SeqCst) >= 1);
                assert!(!enabled.load(Ordering::SeqCst));
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }
            // 5b. Startup panic inside `set_estop_gate(...)` / `set_rt_mode(...)` (on `armd-control`):
            //     caught cleanly, enters SAFE-HOLD without disabling away from rest, transitions to
            //     OWNER_FAILED (NEVER OWNER_LEGACY); deliberate ProcessExit disables and drops on `armd-control`.
            for panic_in_gate in [false, true] {
                let enabled = Arc::new(AtomicBool::new(true));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let panic_gate_arm = Arc::new(AtomicBool::new(false));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.panic_on_rt_mode = !panic_in_gate;
                drv.panic_on_set_estop_gate = Arc::clone(&panic_gate_arm);
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                if panic_in_gate {
                    // Arm AFTER `with_driver` so only handover's `attach_stop_requests -> set_estop_gate`
                    // triggers the panic, proving it executes inside `armd-control`'s `catch_unwind`.
                    panic_gate_arm.store(true, Ordering::Release);
                }
                {
                    let mut inner = sup.inner().write().await;
                    inner.is_torqued = true;
                    inner.safety.set_torque(true).unwrap();
                }
                let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
                cfg.panic_policy = PanicPolicy::StopExecutor;
                assert!(sup.start_executor(cfg).await.is_err());
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(sup.inner().read().await.driver.is_none());
                wait_until_deadline(deadline, "startup panic entered SAFE-HOLD", || {
                    sup.is_detached_safe_hold_active()
                });
                assert_eq!(
                    disables.load(Ordering::SeqCst),
                    0,
                    "DRV-F1: startup panic while torqued must hold in SAFE-HOLD without disabling (panic_in_gate={panic_in_gate})"
                );
                assert!(enabled.load(Ordering::SeqCst));
                let outcome = sup
                    .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
                    .await;
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                assert!(disables.load(Ordering::SeqCst) >= 1);
                assert!(!enabled.load(Ordering::SeqCst));
                wait_until_deadline(deadline, "startup panic SAFE-HOLD dropped driver on ProcessExit", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t
                    .lock()
                    .unwrap()
                    .expect("driver dropped on control thread after ProcessExit");
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 5c. Startup failure while torqued enters SAFE-HOLD, then deliberate ProcessExit disable
            //     stalls past bound: returns TimedOut within bound while `armd-control` retains sole
            //     ownership until unblocked.
            {
                let enabled = Arc::new(AtomicBool::new(true));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                let disable_entered = Arc::new(AtomicBool::new(false));
                drv.block_disable_gate = Some((Arc::clone(&disable_entered), Arc::clone(&gate)));
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                {
                    let mut inner = sup.inner().write().await;
                    inner.is_torqued = true;
                    inner.safety.set_torque(true).unwrap();
                }
                let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
                cfg.panic_policy = PanicPolicy::StopExecutor;
                let hooks = PersistTestHooks {
                    fail_init: Some(false),
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    ..Default::default()
                };
                let res = sup.start_executor_with_hooks(cfg, hooks).await;
                assert!(res.is_err(), "fail_init must return Err");
                assert_eq!(sup.owner_mode(), OWNER_FAILED);
                assert!(
                    sup.inner().try_write().is_ok(),
                    "SupervisorLock must be released (not stuck in OWNER_TRANSFERRING)"
                );
                assert!(sup.inner().read().await.driver.is_none());
                wait_until_deadline(deadline, "startup panic entered SAFE-HOLD", || {
                    sup.is_detached_safe_hold_active()
                });
                assert_eq!(disables.load(Ordering::SeqCst), 0);

                let t0 = Instant::now();
                let outcome = sup
                    .emergency_process_exit_disable_until(Instant::now() + Duration::from_millis(60))
                    .await;
                let elapsed = t0.elapsed();
                assert_eq!(outcome, PanicDisableOutcome::TimedOut);
                assert!(
                    elapsed < Duration::from_millis(500),
                    "stalled ProcessExit disable must return within bounded timeout, took {elapsed:?}"
                );
                assert!(
                    drop_t.lock().unwrap().is_none(),
                    "stalled control thread must retain sole ownership until unblocked"
                );
                // Release the stalled driver so the thread exits cleanly before test end.
                {
                    let (lock, cvar) = &*gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "stalled control thread dropped driver after unblock", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_ne!(dtid, main_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 6. Normal shutdown AND emergency teardown (`emergency_disable_and_join`):
            //    runs exclusively on `armd-control` with 0 DriverLock attempts and detached shell
            //    retains `driver: None`.
            for emergency in [false, true] {
                let enabled = Arc::new(AtomicBool::new(false));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                sup.set_lease_enabled(false).await;
                let handle = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .expect("start executor for shutdown test");
                armd::driver::rt_contract::testing::arm_executor(&handle).await;
                let exec_tid = handle.executor_thread_id();
                wait_until_deadline_async(deadline, ">= 3 releases before shutdown", || {
                    handle.stats().steps.load(Ordering::Relaxed) >= 3
                })
                .await;
                assert!(sup.inner().read().await.driver.is_none());
                if emergency {
                    let outcome = handle.emergency_disable_and_join();
                    assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                    assert!(disables.load(Ordering::SeqCst) >= 1);
                    assert!(!enabled.load(Ordering::SeqCst));
                } else {
                    // DRV-F1: ordinary stop_and_join while energized retains driver in SAFE-HOLD
                    // without disabling away from rest; deliberate ProcessExit then disables and drops.
                    handle.stop_and_join();
                    assert!(handle.is_in_safe_hold());
                    assert_eq!(disables.load(Ordering::SeqCst), 0);
                    assert!(enabled.load(Ordering::SeqCst));
                    assert!(drop_t.lock().unwrap().is_none());
                    let outcome = handle.emergency_disable_and_join();
                    assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                    assert!(disables.load(Ordering::SeqCst) >= 1);
                    assert!(!enabled.load(Ordering::SeqCst));
                }
                wait_until_deadline(deadline, "driver dropped on armd-control", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().expect("driver dropped on armd-control");
                assert_eq!(dtid, exec_tid);
                assert!(on_ctrl);
                assert!(sup.inner().read().await.driver.is_none());
                assert_eq!(sup.driver_lock_attempts(), 0);
                assert_eq!(sup.inner().control_thread_attempts(), 0);
            }

            // 7a. Emergency teardown where disable succeeds (`Confirmed`), THEN driver destructor
            //     stalls: `emergency_disable_and_join()` must return bounded without entering an
            //     unbounded `join()`, and driver remains owned by `armd-control` until unblocked.
            {
                let enabled = Arc::new(AtomicBool::new(false));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let drop_gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.block_drop_gate = Some(Arc::clone(&drop_gate));
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                sup.set_lease_enabled(false).await;
                let hooks = PersistTestHooks {
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    ..Default::default()
                };
                let handle = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .expect("start executor for emergency blocked-drop test");
                armd::driver::rt_contract::testing::arm_executor(&handle).await;
                let exec_tid = handle.executor_thread_id();
                wait_until_deadline_async(deadline, ">= 2 releases before emergency blocked drop", || {
                    handle.stats().steps.load(Ordering::Relaxed) >= 2
                })
                .await;
                let t0 = Instant::now();
                let outcome = handle.emergency_disable_and_join();
                let elapsed = t0.elapsed();
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                assert!(
                    elapsed < Duration::from_millis(500),
                    "emergency teardown must stay bounded when driver Drop stalls, took {elapsed:?}"
                );
                assert!(disables.load(Ordering::SeqCst) >= 1);
                assert!(!enabled.load(Ordering::SeqCst));
                assert!(
                    drop_t.lock().unwrap().is_none(),
                    "stalled destructor must keep driver owned on armd-control until unblocked"
                );
                {
                    let (lock, cvar) = &*drop_gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "blocked emergency Drop finished after unblock", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_eq!(dtid, exec_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 7b. Ordinary teardown (`stop_and_join`) racing a release panic whose panic-disable
            //     stalls: `stop_and_join` is invoked BEFORE the timeout observer fires and must
            //     still wake on timeout and detach instead of blocking in an unbounded `join()`.
            {
                let enabled = Arc::new(AtomicBool::new(false));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let disable_entered = Arc::new(AtomicBool::new(false));
                let disable_gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.block_disable_gate = Some((Arc::clone(&disable_entered), Arc::clone(&disable_gate)));
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                sup.set_lease_enabled(false).await;
                let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
                cfg.panic_policy = PanicPolicy::StopExecutor;
                let tail_panic = Arc::new(AtomicBool::new(false));
                let hooks = PersistTestHooks {
                    panic_in_release_tail_once: Some(tail_panic.clone()),
                    panic_disable_timeout: Some(Duration::from_millis(80)),
                    ..Default::default()
                };
                let handle = sup
                    .start_executor_with_hooks(cfg, hooks)
                    .await
                    .expect("start executor for ordinary teardown racing release panic");
                armd::driver::rt_contract::testing::arm_executor(&handle).await;
                tail_panic.store(true, Ordering::Release);
                let exec_tid = handle.executor_thread_id();
                wait_until_deadline(deadline, "release panic entered SAFE-HOLD", || {
                    handle.is_in_safe_hold()
                });
                assert_eq!(disables.load(Ordering::SeqCst), 0, "release panic must hold without disabling");
                // Ordinary stop_and_join detaches cleanly while SAFE-HOLD remains active.
                let t0 = Instant::now();
                handle.stop_and_join();
                let elapsed = t0.elapsed();
                assert!(
                    elapsed < Duration::from_millis(500),
                    "ordinary stop_and_join during SAFE-HOLD must detach cleanly, took {elapsed:?}"
                );
                assert!(drop_t.lock().unwrap().is_none());
                // Deliberate ProcessExit then enters stalled disable and returns TimedOut within bound.
                let t1 = Instant::now();
                let outcome = handle.emergency_disable_and_join();
                assert_eq!(outcome, PanicDisableOutcome::TimedOut);
                assert!(t1.elapsed() < Duration::from_millis(500));
                assert!(disable_entered.load(Ordering::Acquire));
                assert!(
                    drop_t.lock().unwrap().is_none(),
                    "stalled ProcessExit disable thread must retain sole ownership until unblocked"
                );
                {
                    let (lock, cvar) = &*disable_gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "stalled ProcessExit disable finished after unblock", || {
                    drop_t.lock().unwrap().is_some()
                });
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_eq!(dtid, exec_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 7c. Forced ordinary teardown (`stop_and_join`) detaching a stalled, still-torqued
            //     release: must latch shared E-stop BEFORE detaching, and once unblocked the late
            //     worker must enter SAFE-HOLD (0 disables away from rest) until ProcessExit.
            {
                let enabled = Arc::new(AtomicBool::new(false));
                let disables = Arc::new(AtomicUsize::new(0));
                let drop_t = Arc::new(Mutex::new(None));
                let read_armed = Arc::new(AtomicBool::new(false));
                let read_entered = Arc::new(AtomicBool::new(false));
                let read_gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let mut drv = OwnershipAuditDriver::new(
                    Arc::clone(&enabled),
                    Arc::clone(&disables),
                    Arc::clone(&drop_t),
                );
                drv.block_release_read_gate = Some((Arc::clone(&read_armed), Arc::clone(&read_entered), Arc::clone(&read_gate)));
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                sup.set_lease_enabled(false).await;
                let hooks = PersistTestHooks {
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    ..Default::default()
                };
                let handle = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .expect("start executor for forced teardown stalled-release test");
                armd::driver::rt_contract::testing::arm_executor(&handle).await;
                read_armed.store(true, Ordering::Release);
                let exec_tid = handle.executor_thread_id();
                wait_until_deadline(deadline, "armed release entered stalled read", || {
                    read_entered.load(Ordering::Acquire)
                });
                let t0 = Instant::now();
                handle.stop_and_join();
                let elapsed = t0.elapsed();
                assert!(
                    elapsed < Duration::from_millis(500),
                    "forced stop_and_join must detach stalled release within bound, took {elapsed:?}"
                );
                assert!(
                    sup.inner().read().await.e_stop_latched.load(Ordering::SeqCst),
                    "detaching unconfirmed torqued owner must latch E-stop BEFORE unblocking"
                );
                assert!(drop_t.lock().unwrap().is_none());
                {
                    let (lock, cvar) = &*read_gate;
                    *lock.lock().unwrap() = true;
                    cvar.notify_all();
                }
                wait_until_deadline(deadline, "resumed worker entered SAFE-HOLD without disabling", || {
                    handle.is_in_safe_hold()
                });
                assert_eq!(
                    disables.load(Ordering::SeqCst),
                    0,
                    "DRV-F1: resumed detached torqued worker must hold in SAFE-HOLD, not disable away from rest"
                );
                assert!(enabled.load(Ordering::SeqCst));
                let outcome = handle.emergency_disable_and_join();
                assert_eq!(outcome, PanicDisableOutcome::Confirmed);
                wait_until_deadline(deadline, "ProcessExit disabled and dropped driver", || {
                    drop_t.lock().unwrap().is_some()
                });
                assert!(disables.load(Ordering::SeqCst) >= 1);
                assert!(!enabled.load(Ordering::SeqCst));
                let (dtid, on_ctrl) = drop_t.lock().unwrap().unwrap();
                assert_eq!(dtid, exec_tid);
                assert!(on_ctrl);
                assert_eq!(sup.driver_lock_attempts(), 0);
            }

            // 7d. Ordinary `stop_and_join()` when `armd-persist` is held inside parent-directory
            //     `fsync` past the teardown bound: must complete within bound and detach persistence
            //     instead of hanging indefinitely.
            {
                let dir = tempfile::tempdir().unwrap();
                let calib_path = dir.path().join("gripper_calib_ordinary_stall.json");
                let bus = FakeBus::new(&dm_limits());
                bus.with(|s| {
                    s.immediate_replies = true;
                    s.motors[6].q = 0.05;
                    s.motors[6].tau = 2.0;
                    s.push_all_feedback();
                });
                let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
                    .with_joint_limits(dm_limits())
                    .unwrap();
                drv.read_joint_states().unwrap();
                drv.check_mapping_ranges();
                let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
                sup.set_lease_enabled(false).await;
                sup.inner().write().await.gripper_calib_path = Some(calib_path);
                let body = serde_json::json!({"threshold_rad": 0.10, "store_offset": true});
                let setup = armd::driver::rt_contract::testing::PostReadySetup::new(move |inner, _| {
                    let ep = inner.safety.epoch_id();
                    let s2 = inner.current_admission_stamp();
                    let a2 = inner.check_admission(s2).unwrap();
                    SupervisorInner::start_gripper_zero_check(a2, &body, ep).unwrap();
                });
                let (in_sync_tx, in_sync_rx) = mpsc::sync_channel::<()>(1);
                let sync_gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
                let in_sync_tx = Arc::new(Mutex::new(Some(in_sync_tx)));
                let sync_gate_h = Arc::clone(&sync_gate);
                let hooks = PersistTestHooks {
                    panic_disable_timeout: Some(Duration::from_millis(40)),
                    after_release_fixture_setup: Some(setup.hook()),
                    dir_sync_override: Some(Arc::new(move |_| {
                        if let Some(tx) = in_sync_tx.lock().unwrap().take() {
                            let _ = tx.send(());
                        }
                        let (lock, cvar) = &*sync_gate_h;
                        let mut released = lock.lock().unwrap();
                        while !*released {
                            released = cvar.wait(released).unwrap();
                        }
                        Ok(())
                    })),
                    ..Default::default()
                };
                let handle = sup
                    .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                    .await
                    .expect("start executor for ordinary teardown stalled-fsync test");
                armd::driver::rt_contract::testing::arm_executor(&handle).await;
                setup.request();
                in_sync_rx
                    .recv_timeout(Duration::from_secs(3))
                    .expect("armd-persist must enter dir_sync_override");
                let t0 = Instant::now();
                handle.stop_and_join();
                let elapsed = t0.elapsed();
                assert!(
                    elapsed < Duration::from_millis(500),
                    "ordinary stop_and_join must stay bounded while dir_sync is stalled, took {elapsed:?}"
                );
                let (lock, cvar) = &*sync_gate;
                *lock.lock().unwrap() = true;
                cvar.notify_all();
            }
        });
    });
}

/// L3 lock-proof:
/// 1. Under `DriverSlot::Exclusive` (production `armd-control`) with `ControlThreadGuard` +
///    `ReleaseGuard`, stopped-hold TX and empty-mask stopped-hold never touch any mutex and
///    complete with zero lock attempts.
/// 2. Under `DriverSlot::Legacy` with a contended driver mutex on another OS thread, stopped-hold
///    TX uses non-blocking `try_lock` (skips the tick and increments
///    `TxDiagnostics::stopped_hold_lock_contended`), and an empty hold mask takes NO lock at all.
#[test]
fn l3_stopped_hold_never_blocks_on_driver_mutex_and_empty_mask_takes_no_lock() {
    use armd::diagnostics::tick::{
        reset_stopped_hold_lock_contended, stopped_hold_lock_contended_count, TickStats,
    };
    use armd::rt_core::ops::{CoreOps, ServiceBudget};
    use armd::safety::StopPolicy;
    use armd::transport::MockClock;
    use armd::SupervisorInner;

    run_bounded_fixture(Duration::from_secs(5), "l3_stopped_hold_lock_proof", |_deadline| {
        let build_estopped = |exclusive: bool| {
            let clock = MockClock::new();
            let bus = FakeBus::with_clock(&dm_limits(), clock.clone());
            bus.with(|s| {
                s.immediate_replies = true;
                for (i, m) in s.motors.iter_mut().enumerate() {
                    m.q = if i < 6 { 0.25 } else { 0.0 };
                }
                s.push_all_feedback();
            });
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(dm_limits())
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();
            let mut inner = SupervisorInner::new(ArmConfig {
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            })
            .with_driver(Box::new(drv));
            if exclusive {
                inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
                inner.rt_executor_owned = true;
            }
            inner.lease_enabled = false;
            inner.tick(0.02);
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            inner.apply_stop_policy(StopPolicy::EStopLatch);

            bus.with(|s| s.push_all_feedback());
            let now = Instant::now();
            let budget = ServiceBudget::for_release(now, now + Duration::from_millis(20));
            let _ = inner.poll_hardware(&budget);
            (inner, bus)
        };

        // Part A: Exclusive RT owner under ControlThreadGuard + ReleaseGuard — zero mutexes.
        {
            let (mut inner, _bus) = build_estopped(true);
            let _rt_thread = ControlThreadGuard::enter();
            let _release = ReleaseGuard::enter();
            assert!(inner.service_stopped_measured_hold_complete(0.02, false));
            assert_ne!(inner.owner_hold_mask(), 0);
            assert_eq!(inner.owner_pending_hold_mask(), 0);
            inner.invalidate_owner_driver_snapshot_for_test();
            assert!(!inner.service_stopped_measured_hold_complete(0.02, false));
            assert_eq!(inner.owner_hold_mask(), 0);
            assert!(inner.driver.as_ref().unwrap().is_exclusive());
        }

        // Part B: Legacy owner with contended mutex — non-blocking try_lock + empty-mask zero-lock.
        {
            let (mut inner, _bus) = build_estopped(false);
            assert!(inner.service_stopped_measured_hold_complete(0.02, false));
            assert_ne!(inner.owner_hold_mask(), 0);
            assert_eq!(inner.owner_pending_hold_mask(), 0);

            reset_stopped_hold_lock_contended();
            inner.with_contended_driver_for_test(|core| {
                // 1. Contended non-empty mask: try_lock returns immediately, skips send, counts contention.
                let t0 = Instant::now();
                let sent = core.service_stopped_measured_hold_complete(0.02, false);
                assert!(!sent, "L3: contended stopped-hold must skip send");
                assert!(
                    t0.elapsed() < Duration::from_millis(20),
                    "L3: contended stopped-hold must never block"
                );
                assert_eq!(stopped_hold_lock_contended_count(), 1);
                let snap = TickStats::default().snapshot();
                assert_eq!(snap.tx.stopped_hold_lock_contended, 1);

                // 2. Empty mask while driver mutex is STILL held: takes NO lock at all (counter stays 1).
                core.invalidate_owner_driver_snapshot_for_test();
                let t1 = Instant::now();
                let sent_empty = core.service_stopped_measured_hold_complete(0.02, false);
                assert!(!sent_empty);
                assert_eq!(core.owner_hold_mask(), 0);
                assert!(t1.elapsed() < Duration::from_millis(20));
                assert_eq!(
                    stopped_hold_lock_contended_count(),
                    1,
                    "L3: empty mask must NOT attempt try_lock"
                );
            });
        }
    });
}

#[tokio::test]
async fn pre_transfer_cold_mount_drop_never_polls_unadmitted_driver() {
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let mut workers = armd::rt_core::executor::PrespawnedExecutor::prespawn(&Default::default()).unwrap();
    supervisor.reserve_executor_drop_worker(&mut workers);
    let audit = Arc::new(StartupThreads::default());
    let disables = Arc::new(AtomicUsize::new(0));
    let dropped = Arc::new(Mutex::new(None));
    let mut driver = OwnershipAuditDriver::new(
        Arc::new(AtomicBool::new(true)), disables.clone(), dropped.clone(),
    );
    driver.startup_threads = Some(audit.clone());
    supervisor.try_mount_startup_driver(Box::new(driver)).await.unwrap();
    let hold = supervisor.legacy_safe_hold_control();
    drop(supervisor);

    let deadline = Instant::now() + Duration::from_secs(2);
    wait_until_deadline(deadline, "parked Drop writer owns the cold mount", || hold.ticks() >= 2);
    assert!(hold.holding_unconfirmed());
    assert_eq!(hold.unheld_axis_mask(), 0x7f);
    assert!(audit.safe_hold_read.get().is_none());
    assert_eq!(disables.load(Ordering::SeqCst), 0);
    hold.request_process_exit_disable(deadline);
    assert_eq!(hold.wait_process_exit_until(deadline), PanicDisableOutcome::Confirmed);
    wait_until_deadline(deadline, "explicit ProcessExit drops the cold mount", || dropped.lock().unwrap().is_some());
}
