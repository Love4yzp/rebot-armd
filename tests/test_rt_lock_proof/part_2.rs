
#[test]
fn terminal_capture_lock_proof_action_completion_dwell_saturation_and_positive_controls() {
    use armd::driver::{ArmDriverError, DriverCapabilities, EnableState, JointTarget};
    use armd::model::JointState;
    use std::sync::atomic::AtomicUsize;

    struct CaptureAuditDriver {
        dof: usize,
        enabled: bool,
        positions: Vec<f32>,
        in_capture: Arc<AtomicBool>,
        driver_calls_during_capture: Arc<AtomicUsize>,
    }

    impl CaptureAuditDriver {
        fn note_call(&self) {
            if self.in_capture.load(Ordering::Acquire) {
                self.driver_calls_during_capture.fetch_add(1, Ordering::AcqRel);
            }
        }
    }

    armd::memory_rt_ext!(CaptureAuditDriver);

    impl armd::driver::ArmDriver for CaptureAuditDriver {
        armd::memory_rt_ext!(accessors);

        fn capabilities(&self) -> DriverCapabilities {
            self.note_call();
            DriverCapabilities {
                velocity_feedback: true,
                torque_feedback: true,
                temperature_feedback: true,
                torque_feedforward: false,
                enable_feedback: true,
                load_feedback: false,
            }
        }
        fn enable_state(&self) -> EnableState {
            self.note_call();
            if self.enabled { EnableState::Enabled } else { EnableState::Disabled }
        }
        fn is_feedback_valid(&self) -> bool {
            self.note_call();
            true
        }
        fn feedback_ages(&self) -> Vec<Option<Duration>> {
            self.note_call();
            vec![Some(Duration::from_millis(5)); self.dof]
        }
        fn feedback_instants(&self) -> Vec<Option<Instant>> {
            self.note_call();
            vec![Some(Instant::now()); self.dof]
        }
        fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
            self.note_call();
            dof == self.dof && max_age >= Duration::from_millis(5)
        }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let mut states = Vec::with_capacity(self.dof);
            self.read_cached_joint_states_into(&mut states);
            Ok(states)
        }
        fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
            self.note_call();
            out.clear();
            out.extend(self
                .positions
                .iter()
                .map(|&p| JointState {
                    position: p,
                    velocity: 0.0,
                    torque: 0.0,
                    temperature: 30.0,
                }));
            Some(())
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            self.note_call();
            for (dst, t) in self.positions.iter_mut().zip(targets.iter()) {
                *dst = t.position;
            }
            Ok(())
        }
        fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
            self.note_call();
            self.enabled = enable;
            Ok(())
        }
        fn supports_rt_executor(&self) -> Result<(), &'static str> {
            Ok(())
        }
    }

    run_bounded_fixture(Duration::from_secs(15), "terminal-capture-lock-proof", |deadline| {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async move {
            let in_capture = Arc::new(AtomicBool::new(false));
            let driver_calls_during_capture = Arc::new(AtomicUsize::new(0));
            let drv = CaptureAuditDriver {
                dof: 7,
                enabled: true,
                positions: vec![0.0; 7],
                in_capture: Arc::clone(&in_capture),
                driver_calls_during_capture: Arc::clone(&driver_calls_during_capture),
            };
            let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
            sup.set_lease_enabled(false).await;
            sup.test_set_terminal_capture_drain_paused(true);
            sup.test_set_terminal_capture_push_cap(3);

            // 1) Hold `TerminalBroadcaster`'s internal mutex on another OS thread throughout
            //    action completion, 30 dwell ticks, and ring saturation (6 actions > cap 3).
            //    If `tick_shared`, `finish_action` (with defer), or `capture_edge_terminals`
            //    ever locked `TerminalBroadcaster`, this would deadlock / trip timeout.
            let (held_tx, held_rx) = mpsc::channel();
            let (rel_tx, rel_rx) = mpsc::channel();
            let sup_h = Arc::clone(&sup);
            let tb_holder = thread::spawn(move || {
                let _guard = sup_h.test_lock_terminal_broadcaster();
                let _ = held_tx.send(());
                let _ = rel_rx.recv();
            });
            held_rx.recv_timeout(Duration::from_secs(2)).expect("broadcaster lock held");

            // Track driver calls strictly across the entire `capture_edge_terminals` body.
            let in_cap_hook = Arc::clone(&in_capture);
            sup.inner().write().await.terminal_capture_test_hook =
                Some(Arc::new(move |_, entering| {
                    in_cap_hook.store(entering, Ordering::Release);
                }));

            // Also exercise an in-tick supersession (early `capture_from` via
            // `record_terminal_transition_for`) so that path is audited for 0 driver locks too.
            {
                let mut inner = sup.inner().write().await;
                let _superseded = inner.test_start_zero_heap_jog_rt(0.02, 0.20);
                let _replacement = inner.test_start_zero_heap_jog_rt(-0.02, 0.04);
            }
            for _ in 0..40 {
                sup.control_tick(0.02).await;
                let st = sup.test_terminal_capture_stats();
                if st.captured + st.saturated >= 2 {
                    break;
                }
            }

            // Real in-tick trajectory completions + 30 dwell ticks + saturation (6 total actions
            // into push_cap=3). `terminal_capture_test_hook` spans `capture_edge_terminals` AND
            // early `capture_from` paths so any driver mutex call in record construction or ring
            // flush is caught.
            let baseline_total = {
                let st = sup.test_terminal_capture_stats();
                st.captured + st.saturated
            };
            for i in 0..6 {
                let delta = if i % 2 == 0 { 0.02 } else { -0.02 };
                sup.inner().write().await.test_start_zero_heap_jog_rt(delta, 0.04);
                let target_total = baseline_total + (i + 1) as u64;
                for _ in 0..40 {
                    sup.control_tick(0.02).await;
                    let st = sup.test_terminal_capture_stats();
                    if st.captured + st.saturated >= target_total {
                        break;
                    }
                }
                if i == 0 {
                    let cap_after_first = sup.test_terminal_capture_stats().captured;
                    // 30 dwell ticks after first completion: 0 extra captures, 0 broadcaster locks.
                    for _ in 0..30 {
                        sup.control_tick(0.02).await;
                    }
                    assert_eq!(sup.test_terminal_capture_stats().captured, cap_after_first);
                }
            }
            let stats = sup.test_terminal_capture_stats();
            assert_eq!(stats.captured, 3, "push_cap=3: {stats:?}");
            assert!(stats.saturated >= 3, "actions past push_cap=3 must saturate: {stats:?}");
            assert!(stats.ever_saturated);
            assert_eq!(
                driver_calls_during_capture.load(Ordering::Acquire),
                0,
                "capture_edge_terminals must acquire ZERO driver mutexes"
            );

            // 2) Positive controls inside `capture_edge_terminals`:
            //    (a) Injected broadcaster mutex try_lock fails (`WouldBlock`) while held;
            //    (b) Injected driver mutex call (`hardware_feedback_fresh`) increments driver counter 0 -> 1.
            let sup_probe = Arc::clone(&sup);
            let tb_try_locked = Arc::new(AtomicBool::new(true));
            let tb_try_locked_c = Arc::clone(&tb_try_locked);
            let in_cap_pos = Arc::clone(&in_capture);
            sup.inner().write().await.terminal_capture_test_hook =
                Some(Arc::new(move |inner, entering| {
                    in_cap_pos.store(entering, Ordering::Release);
                    if entering {
                        tb_try_locked_c.store(
                            sup_probe.test_try_lock_terminal_broadcaster(),
                            Ordering::Release,
                        );
                        let _ = inner.hardware_feedback_fresh(Duration::from_millis(250));
                    }
                }));
            sup.control_tick(0.02).await;
            sup.inner().write().await.terminal_capture_test_hook = None;

            assert!(
                !tb_try_locked.load(Ordering::Acquire),
                "positive control: injected broadcaster lock inside capture MUST fail contention check"
            );
            assert!(
                driver_calls_during_capture.load(Ordering::Acquire) >= 1,
                "positive control: injected driver mutex call inside capture MUST be detected"
            );

            let _ = rel_tx.send(());
            tb_holder.join().unwrap();

            // 3) RT Executor lock proof + positive controls on `armd-control`:
            //    Attach `CaptureAuditDriver`, hold `TerminalCaptureChannel::rx`,
            //    `TerminalCaptureChannel::rich_action_cache`, `TerminalBroadcaster`, AND
            //    `DetachedLegacyWriterHold` simultaneously while completing a real RT jog + dwell.
            //    Verify 0 `SupervisorLock`, 0 `TerminalCaptureChannel` (`rx` / `rich_action_cache`),
            //    and 0 driver mutex calls during capture; then verify positive controls catch
            //    injected `SupervisorLock::try_read`, uncontended `channel.rx.lock()`, and
            //    uncontended `rich_action_cache.lock()` on `armd-control`.
            let rt_in_capture = Arc::new(AtomicBool::new(false));
            let rt_driver_calls = Arc::new(AtomicUsize::new(0));
            let rt_drv = CaptureAuditDriver {
                dof: 7,
                enabled: false,
                in_capture: Arc::clone(&rt_in_capture),
                driver_calls_during_capture: Arc::clone(&rt_driver_calls),
                positions: vec![0.0; 7],
            };
            let sup_rt = Arc::new(
                ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(rt_drv)),
            );
            sup_rt.set_lease_enabled(false).await;
            sup_rt.register_ws_connection(1).await.unwrap();
            let inner_lock = Arc::clone(sup_rt.inner());
            let sup_rt_for_hook = Arc::clone(&sup_rt);
            let rt_in_capture_hook = Arc::clone(&rt_in_capture);
            let probe_armed = Arc::new(AtomicBool::new(false));
            let probe_caught = Arc::new(AtomicBool::new(false));
            let armed_c = Arc::clone(&probe_armed);
            let caught_c = Arc::clone(&probe_caught);
            sup_rt.inner().write().await.terminal_capture_test_hook =
                Some(Arc::new(move |inner, entering| {
                    // Span the ENTIRE `capture_edge_terminals` body (`capture_from` + SPSC push):
                    // `entering == true` arms the driver audit window BEFORE record construction,
                    // `entering == false` clears it strictly AFTER the push loop completes.
                    rt_in_capture_hook.store(entering, Ordering::Release);
                    if !entering || !armed_c.swap(false, Ordering::AcqRel) {
                        return;
                    }
                    assert!(on_rt_control_thread());
                    let res_sup = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        let _ = inner_lock.try_read();
                    }));
                    assert!(
                        res_sup.is_err(),
                        "injected SupervisorLock::try_read in capture must panic"
                    );
                    let res_rx = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        sup_rt_for_hook.test_touch_terminal_capture_rx_lock();
                    }));
                    assert!(
                        res_rx.is_err(),
                        "injected uncontended TerminalCaptureChannel::rx.lock() in capture must panic"
                    );
                    let res_cache = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        sup_rt_for_hook.test_touch_terminal_capture_rich_cache_lock();
                    }));
                    assert!(
                        res_cache.is_err(),
                        "injected uncontended TerminalCaptureChannel::rich_action_cache.lock() in capture must panic"
                    );
                    // Positive control: injected driver mutex acquisition strictly inside the
                    // capture window MUST be detected by `rt_driver_calls`.
                    let _ = inner.hardware_feedback_fresh(Duration::from_millis(250));
                    caught_c.store(true, Ordering::Release);
                }));

            let cfg_snap = Arc::new(
                armd::rt_core::requests::motion::MotionConfigSnapshot::from_supervisor(
                    &*sup_rt.inner().read().await,
                ),
            );
            let handle = sup_rt
                .start_executor_with_hooks(
                    ExecutorConfig::for_tests(Duration::from_millis(5)),
                    PersistTestHooks::default(),
                )
                .await
                .unwrap();
            armd::driver::rt_contract::testing::arm_executor(&handle).await;
            let writer_hold = DetachedLegacyWriterHold::acquire(Arc::clone(&sup_rt), deadline);
            // Hold ALL three capture/broadcaster mutexes simultaneously while `armd-control`
            // runs jog completion + dwell: any lock attempt would deadlock/fail before deadline.
            let _hold_rx = sup_rt.test_lock_terminal_capture_rx();
            let _hold_rich = sup_rt.test_lock_terminal_capture_rich_cache();
            let _hold_tb = sup_rt.test_lock_terminal_broadcaster();
            // Drive an actual RT jog completion + dwell under all four held locks.
            wait_until_deadline(deadline, "initial RT publication", || {
                sup_rt.hub().published_seq() >= 2
            });
            let snap = sup_rt.hub().latest().unwrap();
            let from = snap.rt.commanded_positions.clone();
            let mut to = from.clone();
            to[0] += 0.02;
            let msnap = armd::rt_core::requests::motion::MotionPlanSnapshot {
                config: cfg_snap,
                commanded_positions: from.clone(),
                commanded_velocities: vec![0.0; from.len()],
                measured_positions: from.clone(),
                measured_velocities: vec![0.0; from.len()],
                torque_hold: None,
                power_hold: None,
                static_restricted: false,
                holding_after_clear: false,
                mit_active: false,
                has_active_trajectory: false,
                authority: armd::rt_core::requests::motion::PlanAuthority {
                    boot: snap.rt.boot_id,
                    epoch: snap.obs.epoch_id,
                    lease_generation: 0,
                    stop_generation: snap.rt.stop_generation,
                    deadline: Instant::now() + Duration::from_secs(5),
                },
                workspace_revision: snap.rt.workspace_revision,
                motion_config_revision: snap.rt.motion_config_revision,
            };
            let jog_slot = armd::rt_core::requests::motion::prepare_motion(
                &msnap,
                &armd::rt_core::requests::motion::MotionRequest::jog(to, Some(0.05), None),
            )
            .unwrap()
            .slot;
            let auth = armd::rt_core::broker::Authority {
                lease_generation: 0,
                epoch: snap.obs.epoch_id,
                stop_generation: snap.rt.stop_generation,
                config_revision: 0,
                parent_generation: 0,
            };
            let _ = handle
                .broker()
                .lock()
                .unwrap()
                .submit(
                    armd::rt_core::broker::ClientId(1),
                    1,
                    auth,
                    Instant::now() + Duration::from_secs(5),
                    armd::rt_core::broker::Submit::Install(&move |s: &mut armd::rt_core::ops::PlanSlot| {
                        armd::rt_core::requests::motion::stage_jog(s, &jog_slot);
                    }),
                )
                .unwrap();
            wait_until_deadline(deadline, "RT jog completion captured under all held locks", || {
                sup_rt.test_terminal_capture_stats().captured >= 1
            });
            let cap_after_jog = sup_rt.test_terminal_capture_stats().captured;
            let seq0 = sup_rt.hub().published_seq();
            wait_until_deadline(deadline, "RT dwell releases under all held locks", || {
                sup_rt.hub().published_seq() >= seq0 + 5
            });
            assert_eq!(
                sup_rt.test_terminal_capture_stats().captured,
                cap_after_jog,
                "RT dwell must not re-capture completed jog"
            );
            assert_eq!(sup_rt.inner().control_thread_attempts(), 0);
            assert_eq!(
                sup_rt.test_terminal_capture_control_lock_attempts(),
                0,
                "armd-control must perform 0 TerminalCaptureChannel rx/rich_cache lock attempts"
            );
            assert_eq!(
                rt_driver_calls.load(Ordering::Acquire),
                0,
                "armd-control capture must perform 0 driver mutex calls"
            );

            // Release the test mutex holds so the positive controls exercise UNCONTENDED
            // channel.rx.lock() and rich_action_cache.lock() on `armd-control`.
            drop(_hold_tb);
            drop(_hold_rich);
            drop(_hold_rx);

            probe_armed.store(true, Ordering::Release);
            wait_until_deadline(deadline, "capture hook lock positive controls", || {
                probe_caught.load(Ordering::Acquire)
            });
            assert_eq!(sup_rt.inner().control_thread_attempts(), 1);
            assert_eq!(
                sup_rt.test_terminal_capture_control_lock_attempts(),
                2,
                "positive controls must catch BOTH uncontended rx.lock() and rich_action_cache.lock() on armd-control"
            );
            assert!(
                rt_driver_calls.load(Ordering::Acquire) >= 1,
                "positive control: injected driver call inside RT capture window MUST be detected"
            );
            assert_eq!(
                sup_rt.driver_lock_attempts(),
                0,
                "exclusive RT executor must perform 0 DriverLock attempts"
            );

            writer_hold.release();
            handle.stop_and_join();
        });
    });
}

// ============================================================================
// 4. DRV-LOCK: DriverLock positive control, lock-free scripted CAN transport
//    (0 lock attempts + AllocCounts::ZERO), Legacy vs Executor bus-trace parity,
//    and single-writer ownership across start failures & shutdown paths.
// ============================================================================

#[derive(Clone, Copy)]
struct ScriptedMotor {
    id: u16,
    q: f32,
    v: f32,
    tau: f32,
    enabled: bool,
    limits: DamiaoLimits,
    ctrl_mode: u32,
    temperature_c: u8,
}

impl ScriptedMotor {
    fn new(id: u16, limits: DamiaoLimits) -> Self {
        Self {
            id,
            q: 0.0,
            v: 0.0,
            tau: 0.0,
            enabled: false,
            limits,
            ctrl_mode: damiao::CTRL_MODE_POS_VEL,
            temperature_c: 30,
        }
    }

    fn reply_id(&self) -> u16 {
        0x10 + self.id
    }

    fn feedback_frame(&self) -> CanFrame {
        let l = &self.limits;
        let p = damiao::float_to_uint(self.q, l.p_min, l.p_max, 16);
        let v = damiao::float_to_uint(self.v, l.v_min, l.v_max, 12);
        let t = damiao::float_to_uint(self.tau, l.t_min, l.t_max, 12);
        let state = u8::from(self.enabled);
        let data = [
            (state << 4) | (self.id as u8 & 0x0f),
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            (((v & 0x0f) << 4) | ((t >> 8) & 0x0f)) as u8,
            t as u8,
            self.temperature_c,
            self.temperature_c,
        ];
        CanFrame::new_standard(self.reply_id(), &data).unwrap()
    }

    fn reg_reply(&self, op: u8, rid: u8, value: [u8; 4]) -> CanFrame {
        let [lo, hi] = self.id.to_le_bytes();
        CanFrame::new_standard(
            self.reply_id(),
            &[lo, hi, op, rid, value[0], value[1], value[2], value[3]],
        )
        .unwrap()
    }

    fn read_reg(&self, rid: u8) -> Option<[u8; 4]> {
        match rid {
            damiao::RID_ESC_ID => Some(u32::from(self.id).to_le_bytes()),
            damiao::RID_MST_ID => Some((0x10 + u32::from(self.id)).to_le_bytes()),
            damiao::RID_SW_VER => Some(mit_support::SW_VER.to_le_bytes()),
            damiao::RID_CTRL_MODE => Some(self.ctrl_mode.to_le_bytes()),
            damiao::RID_PMAX => Some(self.limits.p_max.to_le_bytes()),
            damiao::RID_VMAX => Some(self.limits.v_max.to_le_bytes()),
            damiao::RID_TMAX => Some(self.limits.t_max.to_le_bytes()),
            damiao::RID_TIMEOUT => Some(0u32.to_le_bytes()),
            _ => None,
        }
    }
}

/// Pure-atomic controls for [`LockFreeScriptedBus`] (zero mutexes, zero allocations).
struct LockFreeBusControls {
    stop_cell: OnceLock<StopRequests>,
    arm_after_j1_threshold_bits: AtomicU64,
    advancing_j1_seen: AtomicU64,
    triggered_gen: AtomicU64,
    trigger_tx_seq: AtomicU64,
    enobufs_target_id: AtomicU32,
    enobufs_remaining: AtomicUsize,
    enobufs_injected: AtomicU64,
    tx_seq: AtomicU64,
    tx_ring_dropped: AtomicU64,
    immediate_replies: AtomicBool,
    follow_commands: AtomicBool,
}

impl LockFreeBusControls {
    fn new(immediate_replies: bool, follow_commands: bool) -> Arc<Self> {
        Arc::new(Self {
            stop_cell: OnceLock::new(),
            arm_after_j1_threshold_bits: AtomicU64::new(0),
            advancing_j1_seen: AtomicU64::new(0),
            triggered_gen: AtomicU64::new(0),
            trigger_tx_seq: AtomicU64::new(u64::MAX),
            enobufs_target_id: AtomicU32::new(0),
            enobufs_remaining: AtomicUsize::new(0),
            enobufs_injected: AtomicU64::new(0),
            tx_seq: AtomicU64::new(0),
            tx_ring_dropped: AtomicU64::new(0),
            immediate_replies: AtomicBool::new(immediate_replies),
            follow_commands: AtomicBool::new(follow_commands),
        })
    }

    fn arm_mid_batch_stop_after_j1_progress(&self, threshold_rad: f32) {
        self.advancing_j1_seen.store(0, Ordering::Release);
        let encoded = (1u64 << 32) | u64::from(threshold_rad.to_bits());
        self.arm_after_j1_threshold_bits.store(encoded, Ordering::Release);
    }

    fn arm_enobufs(&self, target_id: u32, count: usize) {
        self.enobufs_target_id.store(target_id, Ordering::Release);
        self.enobufs_remaining.store(count, Ordering::Release);
    }
}

/// Lock-free, zero-allocation scripted Damiao CAN transport.
///
/// Holds no `Mutex` or `RwLock` anywhere: motors live in a fixed `[ScriptedMotor; 7]` array,
/// RX/pending queues are preallocated `VecDeque`s, and TX frames stream to the test thread
/// through an `rtrb` SPSC ring buffer.
struct LockFreeScriptedBus {
    motors: [ScriptedMotor; 7],
    rx: VecDeque<CanFrame>,
    pending: VecDeque<CanFrame>,
    tx_ring: rtrb::Producer<CanFrame>,
    clock: Option<MockClock>,
    ctrl: Arc<LockFreeBusControls>,
}

impl LockFreeScriptedBus {
    fn new(
        limits: &[DamiaoLimits],
        clock: Option<MockClock>,
        immediate_replies: bool,
        follow_commands: bool,
    ) -> (Self, rtrb::Consumer<CanFrame>, Arc<LockFreeBusControls>) {
        assert_eq!(limits.len(), 7, "LockFreeScriptedBus expects 7-DOF Damiao limits");
        let motors = std::array::from_fn(|i| ScriptedMotor::new(i as u16 + 1, limits[i]));
        let (prod, cons) = rtrb::RingBuffer::<CanFrame>::new(8192);
        let ctrl = LockFreeBusControls::new(immediate_replies, follow_commands);
        let mut bus = Self {
            motors,
            rx: VecDeque::with_capacity(256),
            pending: VecDeque::with_capacity(256),
            tx_ring: prod,
            clock,
            ctrl: Arc::clone(&ctrl),
        };
        bus.push_all_feedback_direct();
        (bus, cons, ctrl)
    }

    fn push_all_feedback_direct(&mut self) {
        for i in 0..7 {
            let f = self.motors[i].feedback_frame();
            if self.rx.len() < self.rx.capacity() {
                self.rx.push_back(f);
            }
        }
    }

    fn push_reply(&mut self, frame: CanFrame) {
        if self.ctrl.immediate_replies.load(Ordering::Acquire) {
            if self.rx.len() < self.rx.capacity() {
                self.rx.push_back(frame);
            }
        } else if self.pending.len() < self.pending.capacity() {
            self.pending.push_back(frame);
        }
    }

    fn handle_frame(&mut self, frame: &CanFrame) {
        if frame.id == 0x7FF {
            let id = u16::from_le_bytes([frame.data[0], frame.data[1]]);
            let (op, rid) = (frame.data[2], frame.data[3]);
            let Some(k) = self.motors.iter().position(|m| m.id == id) else {
                return;
            };
            let reply = match op {
                0xCC => Some(self.motors[k].feedback_frame()),
                damiao::REG_READ => self.motors[k]
                    .read_reg(rid)
                    .map(|val| self.motors[k].reg_reply(damiao::REG_READ, rid, val)),
                damiao::REG_WRITE => {
                    let val = [frame.data[4], frame.data[5], frame.data[6], frame.data[7]];
                    if rid == damiao::RID_CTRL_MODE {
                        self.motors[k].ctrl_mode = u32::from_le_bytes(val);
                    }
                    Some(self.motors[k].reg_reply(damiao::REG_WRITE, rid, val))
                }
                _ => None,
            };
            if let Some(r) = reply {
                self.push_reply(r);
            }
            return;
        }
        let cmd = frame.data;
        if let Some(k) = self.motors.iter().position(|m| u32::from(m.id) == frame.id) {
            if cmd == damiao::CMD_ENABLE {
                self.motors[k].enabled = true;
            } else if cmd == damiao::CMD_DISABLE {
                self.motors[k].enabled = false;
            }
            let fb = self.motors[k].feedback_frame();
            self.push_reply(fb);
            return;
        }
        if let Some(k) = self
            .motors
            .iter()
            .position(|m| u32::from(m.id) + 0x100 == frame.id)
        {
            if self.motors[k].enabled && self.ctrl.follow_commands.load(Ordering::Acquire) {
                self.motors[k].q = f32::from_le_bytes([cmd[0], cmd[1], cmd[2], cmd[3]]);
                self.motors[k].v = 0.0;
            }
            let fb = self.motors[k].feedback_frame();
            self.push_reply(fb);
            return;
        }
        if let Some(k) = self
            .motors
            .iter()
            .position(|m| u32::from(m.id) + 0x300 == frame.id)
        {
            if self.motors[k].enabled && self.ctrl.follow_commands.load(Ordering::Acquire) {
                self.motors[k].q = f32::from_le_bytes([cmd[0], cmd[1], cmd[2], cmd[3]]);
                self.motors[k].v = 0.0;
            }
            let fb = self.motors[k].feedback_frame();
            self.push_reply(fb);
        }
    }
}

impl CanTransport for LockFreeScriptedBus {
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        let target_id = self.ctrl.enobufs_target_id.load(Ordering::Acquire);
        if target_id != 0 && frame.id == target_id {
            let hit = self
                .ctrl
                .enobufs_remaining
                .fetch_update(Ordering::AcqRel, Ordering::Acquire, |n| n.checked_sub(1))
                .is_ok();
            if hit {
                self.ctrl.enobufs_injected.fetch_add(1, Ordering::AcqRel);
                return Err(TransportError::NoBufferSpace);
            }
        }
        self.handle_frame(frame);
        let seq = self.ctrl.tx_seq.fetch_add(1, Ordering::AcqRel);
        if self.tx_ring.push(*frame).is_err() {
            self.ctrl.tx_ring_dropped.fetch_add(1, Ordering::AcqRel);
        }

        let encoded = self.ctrl.arm_after_j1_threshold_bits.load(Ordering::Acquire);
        if encoded != 0 {
            if frame.id == 0x101 {
                let threshold = f32::from_bits(encoded as u32);
                if decode_pos_vel_position(frame) > threshold {
                    self.ctrl.advancing_j1_seen.fetch_add(1, Ordering::AcqRel);
                }
            } else if frame.id == 0x102
                && self.ctrl.advancing_j1_seen.load(Ordering::Acquire) >= 3
                && self
                    .ctrl
                    .arm_after_j1_threshold_bits
                    .compare_exchange(encoded, 0, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
            {
                if let Some(stops) = self.ctrl.stop_cell.get() {
                    let gen = stops.request();
                    self.ctrl.trigger_tx_seq.store(seq, Ordering::Release);
                    self.ctrl.triggered_gen.store(gen, Ordering::Release);
                }
            }
        }
        Ok(())
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        if let Some(f) = self.rx.pop_front() {
            return Ok(f);
        }
        while let Some(f) = self.pending.pop_front() {
            if self.rx.len() < self.rx.capacity() {
                self.rx.push_back(f);
            }
        }
        Err(TransportError::Timeout)
    }

    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        let now = self
            .clock
            .as_ref()
            .map_or_else(Instant::now, DriverClock::now);
        self.receive().map(|f| (f, Some(now)))
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        Ok(())
    }

    fn flush_is_noop(&self) -> bool {
        true
    }

    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.clock
            .clone()
            .map(|c| Arc::new(c) as Arc<dyn DriverClock>)
    }

    fn supports_bounded_flush(&self) -> bool {
        true
    }

    fn supports_nonblocking_rt(&self) -> bool {
        true
    }
}

fn drain_tx_ring(cons: &mut rtrb::Consumer<CanFrame>, out: &mut Vec<CanFrame>) {
    while let Ok(f) = cons.pop() {
        out.push(f);
    }
}

#[test]
fn production_executor_driver_lock_positive_control_counts_and_catches_on_armd_control() {
    run_bounded_fixture(Duration::from_secs(15), "driver-lock-pos-ctrl", |deadline| {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async move {
            let (bus, _rx_trace, _ctrl) = LockFreeScriptedBus::new(&dm_limits(), None, true, true);
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(dm_limits())
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();

            let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
            sup.set_lease_enabled(false).await;
            sup.register_ws_connection(1).await.unwrap();

            // Build a separate contended DriverLock wired to the supervisor's shared
            // `driver_lock_attempts` counter so touching the mutex from `armd-control` would block
            // unless DriverLock intercepts, counts, and panics BEFORE touching std::sync::Mutex.
            let (probe_bus, _, _) = LockFreeScriptedBus::new(&dm_limits(), None, true, true);
            let probe_drv = DamiaoArmDriver::new_without_timeout_check(probe_bus, vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(dm_limits())
                .unwrap();
            let probe_lock = Arc::new(DriverLock::with_counter(
                Box::new(probe_drv),
                sup.driver_lock_attempts_counter(),
            ));
            let (held_tx, held_rx) = mpsc::sync_channel::<()>(1);
            let (rel_tx, rel_rx) = mpsc::sync_channel::<()>(1);
            let holder_lock = Arc::clone(&probe_lock);
            let holder = thread::Builder::new()
                .name("test-drv-lock-holder".into())
                .spawn(move || {
                    let _g = holder_lock.lock().unwrap();
                    let _ = held_tx.send(());
                    let _ = rel_rx.recv_timeout(Duration::from_secs(10));
                })
                .unwrap();
            held_rx
                .recv_timeout(deadline.saturating_duration_since(Instant::now()))
                .expect("holder acquired probe DriverLock");

            let probe_armed = Arc::new(AtomicBool::new(false));
            let probe_done = Arc::new(AtomicBool::new(false));
            let probe_record: Arc<Mutex<Option<(ThreadId, u64, u64, u64, String, String)>>> =
                Arc::new(Mutex::new(None));

            let armed_h = Arc::clone(&probe_armed);
            let done_h = Arc::clone(&probe_done);
            let rec_h = Arc::clone(&probe_record);
            let lock_h = Arc::clone(&probe_lock);
            let hooks = PersistTestHooks {
                before_publish: Some(Arc::new(move || {
                    if !armed_h.swap(false, Ordering::AcqRel) {
                        return;
                    }
                    assert!(on_rt_control_thread());
                    let c0 = lock_h.control_thread_attempts();
                    let p1 = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        drop(lock_h.lock());
                    }))
                    .expect_err("DriverLock::lock must panic on armd-control");
                    let c1 = lock_h.control_thread_attempts();
                    let p2 = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        drop(lock_h.try_lock());
                    }))
                    .expect_err("DriverLock::try_lock must panic on armd-control");
                    let c2 = lock_h.control_thread_attempts();
                    *rec_h.lock().unwrap() = Some((
                        thread::current().id(),
                        c0,
                        c1,
                        c2,
                        panic_payload_to_string(p1),
                        panic_payload_to_string(p2),
                    ));
                    done_h.store(true, Ordering::Release);
                })),
                ..Default::default()
            };

            let handle = sup
                .start_executor_with_hooks(ExecutorConfig::for_tests(Duration::from_millis(5)), hooks)
                .await
                .expect("start executor for DriverLock positive control");
            let exec_tid = handle.executor_thread_id();
            let writer_hold = DetachedLegacyWriterHold::acquire(Arc::clone(&sup), deadline);

            let seq0 = sup.hub().published_seq();
            wait_until_deadline(deadline, ">= 3 baseline releases before DriverLock probe", || {
                sup.hub().published_seq() >= seq0 + 3
            });
            assert_eq!(sup.driver_lock_attempts(), 0);
            assert_eq!(sup.inner().control_thread_attempts(), 0);

            probe_armed.store(true, Ordering::Release);
            wait_until_deadline(deadline, "DriverLock probe executed on armd-control", || {
                probe_done.load(Ordering::Acquire)
            });

            let seq1 = sup.hub().published_seq();
            wait_until_deadline(deadline, ">= 3 releases after DriverLock probe", || {
                sup.hub().published_seq() >= seq1 + 3
            });
            assert!(!handle.is_exited());

            let (tid, c0, c1, c2, msg1, msg2) = probe_record.lock().unwrap().clone().unwrap();
            assert_eq!(tid, exec_tid);
            assert_eq!((c0, c1, c2), (0, 1, 2));
            assert!(msg1.contains("RT control thread") && msg1.contains("DriverLock::lock"), "{msg1}");
            assert!(msg2.contains("RT control thread") && msg2.contains("DriverLock::try_lock"), "{msg2}");
            assert_eq!(sup.driver_lock_attempts(), 2);
            assert_eq!(sup.inner().control_thread_attempts(), 0);

            let _ = rel_tx.send(());
            holder.join().unwrap();
            writer_hold.release();
            handle.stop_and_join();
            assert_eq!(sup.driver_lock_attempts(), 2);
        });
    });

    // Public SupervisorInner::tick + fill_observation positive control under
    // ControlThreadGuard + ReleaseGuard: Legacy DriverSlot panics + counts; Exclusive succeeds
    // with 0 attempts and produces observable CAN TX frames.
    let make_inner = |exclusive: bool| {
        let clock = MockClock::new();
        let (bus, tx_cons, _ctrl) = LockFreeScriptedBus::new(&dm_limits(), Some(clock), true, true);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        drv.set_torque(true).unwrap();
        drv.set_rt_mode(true);
        let counter = Arc::new(AtomicU64::new(0));
        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.is_torqued = true;
        inner.safety.set_torque(true).unwrap();
        if exclusive {
            inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
        } else {
            inner
                .driver
                .as_mut()
                .unwrap()
                .attach_counter(Arc::clone(&counter));
        }
        (inner, tx_cons, counter)
    };

    // Legacy slot fails positive control on tick() and fill_observation().
    {
        let (mut inner, mut tx_cons, counter) = make_inner(false);
        let mut obs = inner.current_observation();
        let mut drained = Vec::new();
        drain_tx_ring(&mut tx_cons, &mut drained);
        drained.clear();
        let _cg = ControlThreadGuard::enter();
        let _rg = ReleaseGuard::enter();
        assert_panics_with(&["RT control thread", "DriverLock::"], || {
            let _ = inner.tick(0.02);
        });
        assert_eq!(counter.load(Ordering::Acquire), 1);
        assert_panics_with(&["RT control thread", "DriverLock::"], || {
            inner.fill_observation(1.0, &mut obs);
        });
        assert_eq!(counter.load(Ordering::Acquire), 2);
    }

    // Exclusive slot succeeds with 0 attempts and emits 7 joint TX frames.
    {
        let (mut inner, mut tx_cons, counter) = make_inner(true);
        let mut drained = Vec::new();
        drain_tx_ring(&mut tx_cons, &mut drained);
        drained.clear();
        let _cg = ControlThreadGuard::enter();
        let _rg = ReleaseGuard::enter();
        let mut obs = inner.tick(0.02);
        inner.fill_observation(1.0, &mut obs);
        drain_tx_ring(&mut tx_cons, &mut drained);
        assert_eq!(counter.load(Ordering::Acquire), 0);
        assert!(obs.driver_capabilities.enable_feedback);
        let target_ids: Vec<u32> = drained
            .iter()
            .filter(|f| is_damiao_target_frame(f.id))
            .map(|f| f.id)
            .collect();
        assert_eq!(target_ids, vec![0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107]);
    }
}

#[test]
fn production_executor_lock_free_transport_zero_locks_and_zero_allocs() {
    run_bounded_fixture(Duration::from_secs(20), "lock-free-zero-alloc", |deadline| {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async move {
            let (bus, mut tx_cons, ctrl) =
                LockFreeScriptedBus::new(&dm_limits(), None, true, true);
            let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(dm_limits())
                .unwrap();
            drv.read_joint_states().unwrap();
            drv.check_mapping_ranges();

            let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv)));
            sup.set_lease_enabled(false).await;
            sup.register_ws_connection(1).await.unwrap();
            let mut cfg = ExecutorConfig::for_tests(Duration::from_millis(5));
            cfg.alloc_timing = true;
            let handle = sup
                .start_executor(cfg)
                .await
                .expect("start production executor with LockFreeScriptedBus");
            armd::driver::rt_contract::testing::arm_executor(&handle).await;
            let allocs_before = handle.stats().total_allocs();
            let init_epoch = sup.hub().latest().unwrap().obs.epoch_id;
            assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
            ctrl.stop_cell
                .set(handle.stop_requests().clone())
                .expect("attach StopRequests to LockFreeScriptedBus");

            let writer_hold = DetachedLegacyWriterHold::acquire(Arc::clone(&sup), deadline);
            assert!(sup.inner().try_read().is_err());

            // 1. Baseline releases while legacy writer is held.
            let seq0 = sup.hub().published_seq();
            wait_until_deadline(deadline, ">= 3 baseline releases", || {
                sup.hub().published_seq() >= seq0 + 3
            });

            // 2. Partial-TX ENOBUFS backpressure carry-over on 0x104 while holding torque.
            let mut tx_trace = Vec::with_capacity(4096);
            drain_tx_ring(&mut tx_cons, &mut tx_trace);
            let trace_before_enobufs = tx_trace.len();
            ctrl.arm_enobufs(0x104, 1);
            wait_until_deadline(deadline, "ENOBUFS injected and carried-over batch drained", || {
                drain_tx_ring(&mut tx_cons, &mut tx_trace);
                ctrl.enobufs_injected.load(Ordering::Acquire) >= 1
                    && tx_trace[trace_before_enobufs..]
                        .iter()
                        .filter(|f| f.id == 0x107)
                        .count()
                        >= 2
            });
            let enobufs_slice: Vec<u32> = tx_trace[trace_before_enobufs..]
                .iter()
                .filter(|f| is_damiao_target_frame(f.id))
                .map(|f| f.id)
                .collect();
            assert!(
                enobufs_slice.windows(7).any(|w| w == [0x101, 0x102, 0x103, 0x104, 0x105, 0x106, 0x107]),
                "carried-over batch after ENOBUFS on 0x104 must complete 0x101..=0x107 in order: {enobufs_slice:?}"
            );

            // 3. Quintic jog + bus-triggered mid-batch urgent stop inhibiting 0x103..=0x107.
            //    Prepare off-thread directly from the published hub snapshot (zero maintenance RPC).
            let pub_snap = sup.hub().latest().expect("published hub snapshot");
            let start = pub_snap.obs.commanded_positions.clone();
            let jog_auth = Authority {
                lease_generation: 0,
                epoch: init_epoch,
                stop_generation: handle.stop_requests().applied(),
                config_revision: 0,
                parent_generation: 0,
            };
            let mut goal = start.clone();
            goal[0] += 0.50;
            ctrl.arm_mid_batch_stop_after_j1_progress(start[0] + 5e-4);

            let req_jog = submit_joint_quintic(&sup, &handle, 2, jog_auth, &start, &goal, 10.0);
            assert!(matches!(
                wait_broker_reply(&handle, req_jog, deadline, |r| matches!(r, Reply::Ack { .. }).then_some(r)),
                Reply::Ack { .. }
            ));

            wait_until_deadline(deadline, "mid-batch urgent stop applied on lock-free bus", || {
                let gen = ctrl.triggered_gen.load(Ordering::Acquire);
                gen > 0 && handle.stop_requests().applied() == gen
            });
            let stop_gen = ctrl.triggered_gen.load(Ordering::Acquire);
            let trigger_seq = ctrl.trigger_tx_seq.load(Ordering::Acquire) as usize;

            wait_until_deadline(deadline, "settled to Armed after mid-batch stop", || {
                sup.hub()
                    .latest()
                    .is_some_and(|s| s.obs.safety_state == SafetyState::Armed)
            });
            let post_seq = sup.hub().published_seq();
            let frozen_pos = sup.hub().latest().unwrap().obs.commanded_positions.clone();

            // Stale-generation command refused STOPPED.
            let req_stale = submit_joint_quintic(&sup, &handle, 3, jog_auth, &frozen_pos, &goal, 1.0);
            assert!(matches!(
                wait_broker_reply(&handle, req_stale, deadline, |r| matches!(r, Reply::Refused { .. }).then_some(r)),
                Reply::Refused { code: "STOPPED", .. }
            ));

            wait_until_deadline(deadline, ">= 3 post-settle releases", || {
                drain_tx_ring(&mut tx_cons, &mut tx_trace);
                sup.hub().published_seq() >= post_seq + 3
            });
            drain_tx_ring(&mut tx_cons, &mut tx_trace);

            // Mid-batch inhibition proof: right after 0x102 at `trigger_seq`, next target is 0x101.
            assert_eq!(tx_trace[trigger_seq].id, 0x102);
            let next_target = tx_trace[trigger_seq + 1..]
                .iter()
                .find(|f| is_damiao_target_frame(f.id))
                .expect("post-stop target batch");
            assert_eq!(
                next_target.id, 0x101,
                "mid-batch urgent stop must inhibit 0x103..=0x107, got 0x{:X}",
                next_target.id
            );
            assert!(
                frozen_pos[0] > start[0] + 5e-4 && frozen_pos[0] < goal[0] - 0.05,
                "expected mid-trajectory freeze: start={}, frozen={}, goal={}",
                start[0],
                frozen_pos[0],
                goal[0]
            );

            // End-to-end DRV-LOCK + B1 + B2 proof BEFORE releasing legacy writer:
            assert_eq!(handle.stop_requests().applied(), stop_gen);
            assert!(!handle.is_exited());
            assert_eq!(
                sup.inner().control_thread_attempts(),
                0,
                "zero SupervisorLock attempts on armd-control"
            );
            assert_eq!(
                sup.driver_lock_attempts(),
                0,
                "zero DriverLock attempts on armd-control"
            );
            assert_eq!(
                ctrl.tx_ring_dropped.load(Ordering::Acquire),
                0,
                "lock-free TX trace ring must not drop any frames"
            );
            assert_eq!(
                handle.stats().total_allocs().delta_since(allocs_before),
                AllocCounts::ZERO,
                "zero allocator ops after fixture enable on lock-free transport: {:?}",
                handle.stats().total_allocs().delta_since(allocs_before)
            );

            writer_hold.release();
            handle.stop_and_join();
            assert_eq!(sup.inner().control_thread_attempts(), 0);
            assert_eq!(sup.driver_lock_attempts(), 0);
            assert_eq!(
                handle.stats().total_allocs().delta_since(allocs_before),
                AllocCounts::ZERO,
            );
        });
    });
}

#[test]
fn legacy_vs_executor_bus_trace_parity_mid_batch_stop_and_partial_tx_carryover() {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum OwnerKind {
        Legacy,
        Executor,
    }

    fn run_mid_batch_stop(owner: OwnerKind) -> (Vec<(u32, [u8; 8])>, usize, f32) {
        let clock = MockClock::new();
        let (bus, mut tx_cons, ctrl) =
            LockFreeScriptedBus::new(&dm_limits(), Some(clock.clone()), true, true);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        drv.set_torque(true).unwrap();

        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.is_torqued = true;
        inner.safety.set_torque(true).unwrap();
        let lock_counter = Arc::new(AtomicU64::new(0));
        match owner {
            OwnerKind::Legacy => {
                inner
                    .driver
                    .as_mut()
                    .unwrap()
                    .attach_counter(Arc::clone(&lock_counter));
            }
            OwnerKind::Executor => {
                inner.driver.as_mut().unwrap().write().unwrap().set_rt_mode(true);
                inner.rt_executor_owned = true;
                inner.safety.set_off_thread_reclaim(true);
                inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
            }
        }

        let stops = StopRequests::new();
        inner.attach_stop_requests(stops.clone());
        let gate = inner.estop_gate();
        inner.driver.as_mut().unwrap().write().unwrap().set_estop_gate(gate);
        ctrl.stop_cell.set(stops.clone()).unwrap();

        // Warm up 1 tick at rest so measured/commanded are synced.
        inner.tick(0.02);
        let mut tx_trace = Vec::new();
        drain_tx_ring(&mut tx_cons, &mut tx_trace);
        tx_trace.clear();
        ctrl.tx_seq.store(0, Ordering::Release);

        let start = inner.commanded_positions.clone();
        let mut goal = start.clone();
        goal[0] += 0.40;
        let ep = inner.safety.epoch_id();
        {
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::jog_action(a, goal, Some(2.0), Some(ep), "joint_move").unwrap();
        }
        ctrl.arm_mid_batch_stop_after_j1_progress(start[0] + 1e-3);

        match owner {
            OwnerKind::Legacy => {
                for _ in 0..40 {
                    clock.advance(Duration::from_millis(20));
                    let _ = inner.tick(0.02);
                    drain_tx_ring(&mut tx_cons, &mut tx_trace);
                }
            }
            OwnerKind::Executor => {
                let (mut fx, _broker, _tw, _fx_stops) =
                    ReleaseFixture::new(inner, BootId(1), Capacities::default());
                fx.dt = 0.02;
                let _cg = ControlThreadGuard::enter();
                for _ in 0..40 {
                    clock.advance(Duration::from_millis(20));
                    let _rg = ReleaseGuard::enter();
                    let _ = fx.step();
                    drain_tx_ring(&mut tx_cons, &mut tx_trace);
                }
                assert_eq!(lock_counter.load(Ordering::Acquire), 0);
            }
        }

        assert_eq!(ctrl.tx_ring_dropped.load(Ordering::Acquire), 0);
        let trigger_seq = ctrl.trigger_tx_seq.load(Ordering::Acquire) as usize;
        assert!(trigger_seq < tx_trace.len(), "{owner:?}: mid-batch stop never triggered");
        assert_eq!(tx_trace[trigger_seq].id, 0x102);
        let target_frames: Vec<(u32, [u8; 8])> = tx_trace
            .iter()
            .filter(|f| is_damiao_target_frame(f.id))
            .map(|f| (f.id, f.data))
            .collect();
        let trigger_target_pos = tx_trace[..=trigger_seq]
            .iter()
            .filter(|f| is_damiao_target_frame(f.id))
            .count()
            - 1;
        let final_j1 = tx_trace
            .iter()
            .rev()
            .find(|f| f.id == 0x101)
            .map(decode_pos_vel_position)
            .unwrap();
        (target_frames, trigger_target_pos, final_j1)
    }

    let (leg_frames, leg_trig, leg_final) = run_mid_batch_stop(OwnerKind::Legacy);
    let (exe_frames, exe_trig, exe_final) = run_mid_batch_stop(OwnerKind::Executor);
    assert_eq!(leg_frames[leg_trig].0, 0x102);
    assert_eq!(leg_frames[leg_trig + 1].0, 0x101, "Legacy must inhibit 0x103..=0x107");
    assert_eq!(exe_frames[exe_trig].0, 0x102);
    assert_eq!(exe_frames[exe_trig + 1].0, 0x101, "Executor must inhibit 0x103..=0x107");
    assert_eq!(leg_trig, exe_trig, "Legacy vs Executor mid-batch trigger index must match");
    assert_eq!(
        leg_frames, exe_frames,
        "Legacy vs Executor mid-batch stop CAN (id, payload) trace must match exactly"
    );
    assert!(
        (leg_final - exe_final).abs() < 1e-4,
        "Legacy vs Executor held J1 position must match: legacy={leg_final}, exec={exe_final}"
    );

    fn run_partial_tx_carryover(owner: OwnerKind) -> Vec<(u32, u32, [u8; 8])> {
        let clock = MockClock::new();
        let (bus, mut tx_cons, ctrl) =
            LockFreeScriptedBus::new(&dm_limits(), Some(clock.clone()), true, true);
        let mut drv = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(dm_limits())
            .unwrap();
        drv.set_tx_budget(TxBudget {
            max_frames: 8,
            max_duration: Duration::from_millis(10),
            frame_max_age: Duration::from_millis(45),
        });
        drv.read_joint_states().unwrap();
        drv.check_mapping_ranges();
        drv.set_torque(true).unwrap();
        drv.set_tx_budget(TxBudget {
            max_frames: 7,
            max_duration: Duration::from_millis(10),
            frame_max_age: Duration::from_millis(45),
        });

        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        inner.is_torqued = true;
        inner.safety.set_torque(true).unwrap();
        let lock_counter = Arc::new(AtomicU64::new(0));
        match owner {
            OwnerKind::Legacy => {
                inner
                    .driver
                    .as_mut()
                    .unwrap()
                    .attach_counter(Arc::clone(&lock_counter));
            }
            OwnerKind::Executor => {
                inner.driver.as_mut().unwrap().write().unwrap().set_rt_mode(true);
                inner.rt_executor_owned = true;
                inner.safety.set_off_thread_reclaim(true);
                inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
            }
        }
        inner.tick(0.02);
        let mut tx_trace = Vec::new();
        drain_tx_ring(&mut tx_cons, &mut tx_trace);
        tx_trace.clear();

        let start = inner.commanded_positions.clone();
        let mut goal = start.clone();
        goal[0] += 0.25;
        let ep = inner.safety.epoch_id();
        {
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::jog_action(a, goal, Some(1.0), Some(ep), "joint_move").unwrap();
        }
        // Inject 1 ENOBUFS on 0x104 on tick 1 -> tick 1 emits 0x101..=0x103 and defers 0x104..=0x107;
        // tick 2 drains carried-over 0x104..=0x107 and sends fresh joints within budget.
        ctrl.arm_enobufs(0x104, 1);

        let mut per_tick_frames = Vec::new();
        match owner {
            OwnerKind::Legacy => {
                for tick in 1u32..=4 {
                    clock.advance(Duration::from_millis(20));
                    let _ = inner.tick(0.02);
                    drain_tx_ring(&mut tx_cons, &mut tx_trace);
                    for f in tx_trace.drain(..) {
                        if is_damiao_target_frame(f.id) {
                            per_tick_frames.push((tick, f.id, f.data));
                        }
                    }
                }
            }
            OwnerKind::Executor => {
                let (mut fx, _broker, _tw, _fx_stops) =
                    ReleaseFixture::new(inner, BootId(2), Capacities::default());
                fx.dt = 0.02;
                let _cg = ControlThreadGuard::enter();
                for tick in 1u32..=4 {
                    clock.advance(Duration::from_millis(20));
                    let _rg = ReleaseGuard::enter();
                    let _ = fx.step();
                    drain_tx_ring(&mut tx_cons, &mut tx_trace);
                    for f in tx_trace.drain(..) {
                        if is_damiao_target_frame(f.id) {
                            per_tick_frames.push((tick, f.id, f.data));
                        }
                    }
                }
                assert_eq!(lock_counter.load(Ordering::Acquire), 0);
            }
        }
        assert_eq!(ctrl.tx_ring_dropped.load(Ordering::Acquire), 0);
        assert_eq!(ctrl.enobufs_injected.load(Ordering::Acquire), 1);
        per_tick_frames
    }

    let leg_carry = run_partial_tx_carryover(OwnerKind::Legacy);
    let exe_carry = run_partial_tx_carryover(OwnerKind::Executor);
    // Tick 1 emitted only 0x101, 0x102, 0x103; tick 2 led with carried-over 0x104..=0x107.
    let leg_t1: Vec<u32> = leg_carry.iter().filter(|&&(t, _, _)| t == 1).map(|&(_, id, _)| id).collect();
    let leg_t2: Vec<u32> = leg_carry.iter().filter(|&&(t, _, _)| t == 2).map(|&(_, id, _)| id).collect();
    assert_eq!(leg_t1, vec![0x101, 0x102, 0x103]);
    assert_eq!(&leg_t2[..4], &[0x104, 0x105, 0x106, 0x107]);
    assert_eq!(
        leg_carry, exe_carry,
        "Legacy vs Executor partial-TX ENOBUFS carry-over (tick, id, payload) trace must match exactly"
    );
}

#[derive(Default)]
struct StartupThreads {
    disarm_probe: OnceLock<ThreadId>,
    safe_hold_read: OnceLock<ThreadId>,
}

struct OwnershipAuditDriver {
    dof: usize,
    panic_on_rt_mode: bool,
    panic_on_set_estop_gate: Arc<AtomicBool>,
    panic_on_enable_state: Arc<AtomicBool>,
    unsupported_reason: Option<&'static str>,
    block_pos_limits_gate: Option<(Arc<AtomicBool>, Arc<(Mutex<bool>, std::sync::Condvar)>)>,
    block_supports_rt_gate: Option<Arc<(Mutex<bool>, std::sync::Condvar)>>,
    block_set_estop_gate: Option<(Arc<AtomicBool>, Arc<(Mutex<bool>, std::sync::Condvar)>)>,
    block_rt_mode_gate: Option<Arc<(Mutex<bool>, std::sync::Condvar)>>,
    block_enable_state_gate: Option<(Arc<AtomicBool>, Arc<(Mutex<bool>, std::sync::Condvar)>)>,
    block_release_read_gate: Option<(Arc<AtomicBool>, Arc<AtomicBool>, Arc<(Mutex<bool>, std::sync::Condvar)>)>,
    block_disable_gate: Option<(Arc<AtomicBool>, Arc<(Mutex<bool>, std::sync::Condvar)>)>,
    block_drop_gate: Option<Arc<(Mutex<bool>, std::sync::Condvar)>>,
    release_reads: Arc<AtomicUsize>,
    startup_threads: Option<Arc<StartupThreads>>,
    enabled: Arc<AtomicBool>,
    disable_calls: Arc<AtomicUsize>,
    drop_thread: Arc<Mutex<Option<(ThreadId, bool)>>>,
}
