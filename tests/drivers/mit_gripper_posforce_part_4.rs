
#[test]
fn pos_force_slow_travel_high_torque_progress_window_and_true_stall() {
    use std::sync::{Arc, Mutex};
    use armd::driver::{ArmDriverError, DriverCapabilities, EnableState, MotorCurrentCap};
    use armd::model::JointState;
    use armd::motion::{GripperCommand, GripperRequest};
    use armd::supervisor::SupervisorInner;

    struct SlowTravelState {
        q_phys: f32,
        q_reported: f32,
        v_reported: f32,
        tau: f32,
        enabled: EnableState,
        stop_at: Option<f32>,
        travel_tau: f32,
        stall_tau: f32,
        speed: f32,
        dt: f32,
        tick_count: u64,
        fb_every_n_ticks: u64,
        jitter_amp: f32,
        close_speed_cap: Option<f32>,
    }
    struct SlowTravelDriver(Arc<Mutex<SlowTravelState>>);
    impl ArmDriver for SlowTravelDriver {
        fn capabilities(&self) -> DriverCapabilities {
            DriverCapabilities { velocity_feedback: true, torque_feedback: true, temperature_feedback: true,
                torque_feedforward: false, enable_feedback: true, load_feedback: false }
        }
        fn enable_state(&self) -> EnableState { self.0.lock().unwrap().enabled }
        fn is_feedback_valid(&self) -> bool { true }
        fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); 7] }
        fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
            let s = self.0.lock().unwrap();
            Ok((0..7).map(|i| {
                if i == J7 {
                    JointState { position: s.q_reported, velocity: s.v_reported, torque: s.tau, temperature: 30.0 }
                } else {
                    JointState { position: 0.0, velocity: 0.0, torque: 0.0, temperature: 30.0 }
                }
            }).collect())
        }
        fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
            let mut s = self.0.lock().unwrap();
            if let Some(t) = targets.get(J7) {
                s.tick_count += 1;
                let max_step = s.speed * s.dt;
                let delta = (t.position - s.q_phys).clamp(-max_step, max_step);
                let mut next_q = s.q_phys + delta;
                let hit_stop = if let Some(stop) = s.stop_at {
                    if next_q >= stop {
                        next_q = stop;
                        true
                    } else {
                        false
                    }
                } else {
                    false
                };
                s.q_phys = next_q;
                s.tau = if hit_stop { s.stall_tau } else if delta.abs() > 1e-6 { s.travel_tau } else { 0.0 };
                if s.tick_count.is_multiple_of(s.fb_every_n_ticks) {
                    let jitter = if s.jitter_amp > 0.0 {
                        if (s.tick_count / s.fb_every_n_ticks).is_multiple_of(2) { s.jitter_amp } else { -s.jitter_amp }
                    } else {
                        0.0
                    };
                    s.q_reported = s.q_phys + jitter;
                }
                // Deliberately report low instantaneous velocity (<= speed, e.g. 0.0) so only
                // windowed position progress distinguishes slow travel from a true stall.
                s.v_reported = 0.0;
            }
            Ok(())
        }
        fn set_torque(&mut self, on: bool) -> Result<(), ArmDriverError> {
            self.0.lock().unwrap().enabled = if on { EnableState::Enabled } else { EnableState::Disabled };
            Ok(())
        }
        armd::ext_accessors!(pos_force);
    }
    impl armd::driver::PosForceExt for SlowTravelDriver {
        fn motor_current_cap(&self) -> Option<MotorCurrentCap> {
            let cap = self.0.lock().unwrap().close_speed_cap?;
            Some(MotorCurrentCap {
                joint: J7, mode: "pos_force", current_raw: Some(460), active: true, calibrated: false,
                ceiling_torque_nm: None, torque_reference: None, close_speed_rad_s: Some(cap), note: "",
            })
        }
    }

    let make_sup = |start_q: f32, speed: f32, stop_at: Option<f32>, travel_tau: f32, stall_tau: f32, fb_every: u64, jitter: f32| {
        let st = Arc::new(Mutex::new(SlowTravelState {
            q_phys: start_q,
            q_reported: start_q,
            v_reported: 0.0,
            tau: 0.0,
            enabled: EnableState::Disabled,
            stop_at,
            travel_tau,
            stall_tau,
            speed,
            dt: 0.02,
            tick_count: 0,
            fb_every_n_ticks: fb_every,
            jitter_amp: jitter,
            close_speed_cap: None,
        }));
        let mut sup = SupervisorInner::new(ArmConfig::rebot_dm()).with_driver(Box::new(SlowTravelDriver(st.clone())));
        sup.lease_enabled = false;
        sup.tick(0.02);
        { let __s = sup.current_admission_stamp(); sup.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
        sup.tick(0.02);
        (sup, st)
    };

    // 1a. Slow non-grasp travel at 0.06 rad/s near ceiling torque (0.55 N·m >= 0.444 N·m)
    //     completes cleanly without false stall latch.
    {
        let (mut sup, _) = make_sup(-0.5, 0.06, None, 0.55, 0.55, 1, 0.0);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: 0.06, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let mut done = None;
        for _ in 0..800 {
            sup.tick(0.02);
            assert!(!sup.gripper_stalled, "0.06 rad/s free travel falsely latched stall at q={}", sup.measured_positions[J7]);
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.expect("0.06 rad/s non-grasp close did not finish");
        assert_eq!((a.id, a.state.as_str()), (id, "done"), "{a:?}");
        assert!(sup.measured_positions[J7].abs() < 0.05);
    }

    // 1b. Slow grasp at 0.06 rad/s with 0.55 N·m travel torque advances from -2.5 to object at -2.0
    //     without premature Squeeze, then holds cleanly at -2.0.
    {
        let (mut sup, _) = make_sup(-2.5, 0.06, Some(-2.0), 0.55, 0.55, 1, 0.0);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 0.06, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let mut done = None;
        for _ in 0..1000 {
            sup.tick(0.02);
            if sup.measured_positions[J7] < -2.02 {
                assert!(!sup.gripper_stalled, "0.06 rad/s grasp falsely stalled before -2.0 at {}", sup.measured_positions[J7]);
                if let Some(active) = &sup.active_trajectory {
                    if let armd::motion::Reference::Gripper(gm) = &active.reference {
                        assert!(gm.contact_rad.is_none(), "premature contact at {}", sup.measured_positions[J7]);
                    }
                }
            }
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.expect("0.06 rad/s grasp did not finish");
        assert_eq!((a.id, a.state.as_str(), a.holding), (id, "done", Some(true)), "{a:?}");
        assert!((sup.measured_positions[J7] - (-2.0)).abs() < 0.05, "ended at {}", sup.measured_positions[J7]);
    }

    // 2. Slow travel at raw speeds 1, 2, 3 (0.01, 0.02, 0.03 rad/s) at 0.55 N·m with repeated
    //    feedback samples (updating every 2 ticks / 40 ms cadence) AND variable dt (0.01, 0.02, 0.04 s)
    //    completes without false stall latch or premature squeeze.
    let dts = [0.01_f64, 0.02, 0.04];
    for speed in [0.01_f32, 0.02, 0.03] {
        let (mut sup, st) = make_sup(-0.12, speed, None, 0.55, 0.55, 2, 0.0);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: f64::from(speed), timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let mut done = None;
        for step in 0..1500 {
            let dt = dts[step % dts.len()];
            st.lock().unwrap().dt = dt as f32;
            sup.tick(dt);
            assert!(!sup.gripper_stalled, "speed={speed} falsely latched stall at step={step} q={}", sup.measured_positions[J7]);
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.unwrap_or_else(|| panic!("speed={speed} variable-dt repeated-fb close did not finish"));
        assert_eq!((a.id, a.state.as_str()), (id, "done"), "speed={speed}: {a:?}");
        assert!(sup.measured_positions[J7].abs() < 0.05, "speed={speed} ended at {}", sup.measured_positions[J7]);
    }
    // Also verify grasp=true at raw 1 (0.01 rad/s) with 40 ms repeated feedback + variable dt
    // advances from -0.50 to stop -0.40 without premature squeeze before holding.
    {
        let (mut sup, st) = make_sup(-0.50, 0.01, Some(-0.40), 0.55, 0.55, 2, 0.0);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 0.01, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let mut done = None;
        for step in 0..1500 {
            let dt = dts[step % dts.len()];
            st.lock().unwrap().dt = dt as f32;
            sup.tick(dt);
            if sup.measured_positions[J7] < -0.42 {
                assert!(!sup.gripper_stalled, "0.01 rad/s grasp falsely stalled at {}", sup.measured_positions[J7]);
                if let Some(active) = &sup.active_trajectory {
                    if let armd::motion::Reference::Gripper(gm) = &active.reference {
                        assert!(gm.contact_rad.is_none(), "0.01 rad/s grasp premature contact at {}", sup.measured_positions[J7]);
                    }
                }
            }
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.expect("0.01 rad/s variable-dt grasp did not finish");
        assert_eq!((a.id, a.state.as_str(), a.holding), (id, "done", Some(true)), "{a:?}");
        assert!((sup.measured_positions[J7] - (-0.40)).abs() < 0.05, "ended at {}", sup.measured_positions[J7]);
    }

    // 3. True stall (c300 pattern at -5.547 rad, 0.56 N·m, with +-0.0004 rad = 0.0008 rad
    //    peak-to-peak encoder jitter) still latches stall and fails with GRIPPER_TIMEOUT within <= 0.5 s.
    {
        let (mut sup, st) = make_sup(-5.6401, 0.30, Some(-5.547), 0.35, 0.56, 1, 0.0004);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: Some(30.0), tag: None },
            ep,
        )) } }.unwrap();
        let mut hit_stop_tick: Option<usize> = None;
        let mut done_tick: Option<usize> = None;
        let mut done = None;
        for tick in 0..200 {
            sup.tick(0.02);
            if hit_stop_tick.is_none() && (st.lock().unwrap().q_phys - (-5.547)).abs() < 1e-4 {
                hit_stop_tick = Some(tick);
            }
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() {
                done_tick = Some(tick);
                done = Some(a);
                break;
            }
        }
        let a = done.expect("true stall with 0.0008 rad peak-to-peak jitter did not finish");
        assert_eq!((a.id, a.state.as_str(), a.code.as_deref()), (id, "failed", Some("GRIPPER_TIMEOUT")), "{a:?}");
        assert!(sup.gripper_stalled && sup.gripper_stall_sign > 0.0);
        let detect_s = (done_tick.unwrap() - hit_stop_tick.expect("never reached -5.547")) as f64 * 0.02;
        assert!(detect_s <= 0.50, "c300 stall took {detect_s:.2} s (> 0.50 s bound)");
    }

    // 3b. Oscillating jam (+-0.005 rad = 0.010 rad peak-to-peak, 5x the 0.002 rad progress eps)
    //     around -3.0 rad with a 30 s action timeout must NOT keep resetting the stall timer and
    //     MUST fail with GRIPPER_TIMEOUT within <= 0.50 s after progress stops.
    for (label, planned_speed, cap_opt) in [
        ("fast_0.30", 1.0_f64, Some(0.30_f32)),
        ("slow_0.06", 0.06_f64, None),
    ] {
        let (mut sup, st) = make_sup(-3.10, 0.30, Some(-3.0), 0.35, 0.65, 1, 0.005);
        st.lock().unwrap().close_speed_cap = cap_opt;
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: false, speed: planned_speed, timeout_s: Some(30.0), tag: None },
            ep,
        )) } }.unwrap();
        let mut hit_stop_tick: Option<usize> = None;
        let mut done_tick: Option<usize> = None;
        let mut done = None;
        for tick in 0..400 {
            sup.tick(0.02);
            if hit_stop_tick.is_none() && (st.lock().unwrap().q_phys - (-3.0)).abs() < 1e-4 {
                hit_stop_tick = Some(tick);
            }
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() {
                done_tick = Some(tick);
                done = Some(a);
                break;
            }
        }
        let a = done.unwrap_or_else(|| panic!("{label}: oscillating jam did not fail within 8 s"));
        assert_eq!((a.id, a.state.as_str(), a.code.as_deref()), (id, "failed", Some("GRIPPER_TIMEOUT")), "{label}: {a:?}");
        assert!(sup.gripper_stalled && sup.gripper_stall_sign > 0.0, "{label}: stall latch not set");
        let detect_s = (done_tick.unwrap() - hit_stop_tick.expect("never reached jam stop")) as f64 * 0.02;
        assert!(detect_s <= 0.50, "{label}: oscillating jam took {detect_s:.2} s (> 0.50 s bound)");
    }

    // 3c. Empty-jaw close (both grasp=false and grasp=true) with a sustained 0.75 N·m torque bump
    //     while moving (above old 0.60 N·m contact threshold, below 0.80 N·m measured free-motion
    //     peak) completes cleanly all the way to 0.0 rad without premature contact or stall.
    for grasp in [false, true] {
        let (mut sup, st) = make_sup(-2.0, 0.29, None, 0.75, 0.75, 1, 0.0);
        st.lock().unwrap().close_speed_cap = Some(0.30);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp, speed: 1.0, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let mut done = None;
        for _ in 0..800 {
            sup.tick(0.02);
            assert!(!sup.gripper_stalled, "grasp={grasp}: 0.75 N·m moving bump falsely latched stall at {}", sup.measured_positions[J7]);
            if sup.measured_positions[J7] < -0.20 {
                if let Some(active) = &sup.active_trajectory {
                    if let armd::motion::Reference::Gripper(gm) = &active.reference {
                        assert!(gm.contact_rad.is_none(), "grasp={grasp}: 0.75 N·m moving bump falsely triggered contact at {}", sup.measured_positions[J7]);
                    }
                }
            }
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.unwrap_or_else(|| panic!("grasp={grasp}: empty-jaw close with 0.75 N·m bump did not finish"));
        assert_eq!(a.id, id);
        assert_eq!(a.state, "done", "grasp={grasp}: {a:?}");
        if grasp {
            assert_eq!(a.holding, Some(false), "empty-jaw grasp falsely reported holding=true: {a:?}");
        }
        assert!(sup.measured_positions[J7].abs() < 0.05, "grasp={grasp}: ended short at {}", sup.measured_positions[J7]);
    }

    // 3d. Grasp hitting a stopped object with 0.65 N·m (>= 0.60 N·m contact_torque_nm, below 0.82 N·m
    //     moving floor) still detects contact once net progress stops and finishes holding=true.
    {
        let (mut sup, st) = make_sup(-2.5, 0.29, Some(-2.0), 0.35, 0.65, 1, 0.0);
        st.lock().unwrap().close_speed_cap = Some(0.30);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 1.0, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        let mut done = None;
        for _ in 0..600 {
            sup.tick(0.02);
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.expect("0.65 N·m stopped grasp did not finish");
        assert_eq!((a.id, a.state.as_str(), a.holding), (id, "done", Some(true)), "{a:?}");
        assert!((sup.measured_positions[J7] - (-2.0)).abs() < 0.05, "ended at {}", sup.measured_positions[J7]);
    }

    // 4. Realistic lag (>= 0.30 rad) when planned_speed = 0.29 rad/s (close_speed_rad_s = 0.299)
    //    while the physical jaw moves at 0.06 rad/s:
    //    4a. Non-grasp move(0.0) with near-ceiling torque 0.78 N·m (above 0.444 and 0.60, below 1.0 cap)
    //        completes cleanly as `done` without false stall latch.
    {
        let (mut sup, st) = make_sup(-2.0, 0.06, None, 0.78, 0.78, 1, 0.0);
        st.lock().unwrap().close_speed_cap = Some(0.299);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Move, fraction: Some(0.0), grasp: false, speed: 1.0, timeout_s: Some(45.0), tag: None },
            ep,
        )) } }.unwrap();
        let mut saw_lag_ge_030 = false;
        let mut done = None;
        for _ in 0..2200 {
            sup.tick(0.02);
            if sup.commanded_positions[J7] - sup.measured_positions[J7] >= 0.30 {
                saw_lag_ge_030 = true;
            }
            assert!(!sup.gripper_stalled, "lagging non-grasp move at 0.78 N·m falsely stalled at q={}", sup.measured_positions[J7]);
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.expect("lagging non-grasp move at 0.78 N·m did not finish");
        assert!(saw_lag_ge_030, "expected >= 0.30 rad following lag during travel");
        assert_eq!((a.id, a.state.as_str()), (id, "done"), "{a:?}");
        assert!(sup.measured_positions[J7].abs() < 0.05);
    }

    //    4b. Grasp close (grasp: true) at planned_speed = 0.29 rad/s while physical jaw moves at
    //        0.06 rad/s with lag >= 0.30 rad and torque 0.55 N·m (above 0.444, below 0.60):
    //        does NOT falsely trip lag_hit, stall, or stillness while advancing, reaches object at -2.0,
    //        and finishes `done` with `holding == Some(true)`.
    {
        let (mut sup, st) = make_sup(-2.6, 0.06, Some(-2.0), 0.55, 0.55, 1, 0.0);
        st.lock().unwrap().close_speed_cap = Some(0.299);
        let ep = sup.safety.epoch_id();
        let (id, _) = { let s = sup.current_admission_stamp(); { let __s = s; sup.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
            GripperRequest { command: GripperCommand::Close, fraction: None, grasp: true, speed: 1.0, timeout_s: None, tag: None },
            ep,
        )) } }.unwrap();
        match &sup.active_trajectory.as_ref().unwrap().reference {
            armd::motion::Reference::Gripper(gm) => assert_eq!(gm.planned_speed, 0.29),
            other => panic!("expected Gripper reference, got {other:?}"),
        }
        let mut saw_lag_ge_030 = false;
        let mut done = None;
        for _ in 0..1000 {
            sup.tick(0.02);
            if sup.measured_positions[J7] < -2.02 {
                if sup.commanded_positions[J7] - sup.measured_positions[J7] >= 0.30 {
                    saw_lag_ge_030 = true;
                }
                assert!(!sup.gripper_stalled, "lagging grasp falsely stalled before -2.0 at {}", sup.measured_positions[J7]);
                if let Some(active) = &sup.active_trajectory {
                    if let armd::motion::Reference::Gripper(gm) = &active.reference {
                        assert!(gm.contact_rad.is_none(), "lagging grasp falsely tripped contact at {}", sup.measured_positions[J7]);
                    }
                }
            }
            let a = sup.last_action.clone().unwrap();
            if !a.is_running() { done = Some(a); break; }
        }
        let a = done.expect("lagging grasp did not finish");
        assert!(saw_lag_ge_030, "expected >= 0.30 rad following lag during grasp travel");
        assert_eq!((a.id, a.state.as_str(), a.holding), (id, "done", Some(true)), "{a:?}");
        assert!((sup.measured_positions[J7] - (-2.0)).abs() < 0.05, "ended at {}", sup.measured_positions[J7]);
    }
}

/// Post-merge Item 2: J7 refresh must never declare Ready on a stationary reply while newer
/// J7 motion or fault replies are still queued beyond the single-pass RX budget.
///
/// Covers both `RefreshBeforeRestore` (`already_mode_4 = false`) and `PreEnableRefresh`
/// (`already_mode_4 = true`):
/// 1. Stationary J7 reply followed by 63 filler frames (exhausting the 64-frame RX pass) and a
///    queued J7 fault (`0x08`) or moving (`v = 0.5`) reply -> first poll stays `Pending` (NOT
///    Ready, zero mode-write / 0x307 hold / CMD_ENABLE); second poll drains the queued reply
///    and fails closed reporting the fault / motion.
/// 2. Budgeted poll (`max_rx_frames = 4`): stationary J7 reply + 2 filler + J7 fault `0x08`
///    followed by a trailing stationary J7 reply -> vetoes immediately with fault `status 8`
///    (trailing benign reply cannot mask the intervening fault).
/// 3. Stationary J7 reply followed by an un-drained backlog past the 50 ms deadline -> stays
///    `Pending` before the deadline and fails closed at the deadline.
#[test]
fn enable_refresh_waits_for_empty_queue_and_reports_queued_fault_or_motion_beyond_rx_budget() {
    let is_j7_refresh = |f: &CanFrame| f.id == 0x7FF && f.data[0] == 7 && f.data[1] == 0 && f.data[2] == 0xCC;

    let drive_to_active_refresh = |already_mode_4: bool| {
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = 0.1 * i as f32;
            }
            s.motors[J7].q = -1.0;
            if already_mode_4 {
                s.motors[J7].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_FORCE);
            }
        });
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits())
            .unwrap()
            .with_gripper_pos_force(pf())
            .unwrap();
        d.read_joint_states().unwrap();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        // Age J7 feedback past 100 ms without polling so enable enters `RefreshBeforeRestore`
        // (when !already_mode_4) or `PreEnableRefresh` (after readback, when already_mode_4).
        clock.advance(Duration::from_millis(120));
        bus.with(|s| s.motors[J7].mute_feedback = true);
        bus.clear_log();
        let mut p = d.begin_torque(true).unwrap();
        let wake = loop {
            match p {
                armd::driver::TorqueProgress::Pending { wake }
                    if bus.tx_log().iter().any(is_j7_refresh) && wake > clock.now() => break wake,
                armd::driver::TorqueProgress::Pending { .. } => {
                    clock.advance(Duration::from_micros(500));
                    p = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
                }
                armd::driver::TorqueProgress::Done(_) => panic!("finished before refresh"),
            }
        };
        bus.clear_log();
        (d, bus, clock, wake)
    };

    // 1. Stationary reply followed by 63 filler frames + queued fault (0x08) or moving (v=0.5)
    //    reply beyond the 64-frame RX budget -> poll 1 stays Pending, poll 2 reports fault/motion.
    for already_mode_4 in [false, true] {
        for (label, v, st_ovr, expect_substr) in [
            ("fault_0x08", 0.0_f32, Some(0x08u8), "status 8"),
            ("moving", 0.5_f32, None, "still false"),
        ] {
            let (mut d, bus, clock, _wake) = drive_to_active_refresh(already_mode_4);
            clock.advance(Duration::from_millis(2));
            bus.with(|s| {
                s.motors[J7].mute_feedback = false;
                s.motors[J7].v = 0.0;
                s.motors[J7].state_override = None;
                let safe_j7 = s.motors[J7].feedback_frame();
                let filler = s.motors[0].feedback_frame();
                s.motors[J7].v = v;
                s.motors[J7].state_override = st_ovr;
                let bad_j7 = s.motors[J7].feedback_frame();
                s.rx.push_back(safe_j7);
                for _ in 0..63 {
                    s.rx.push_back(filler);
                }
                // Frame 65 (beyond the 64-frame RX pass budget): newer J7 fault / motion!
                s.rx.push_back(bad_j7);
            });

            // Poll 1: reads frames 1..=64 (including safe_j7), does NOT observe empty queue ->
            // MUST remain Pending and emit NO mode-write, NO 0x307 hold, NO CMD_ENABLE!
            let p1 = d
                .poll_torque(clock.now() + Duration::from_millis(5))
                .unwrap_or_else(|e| panic!("already_mode_4={already_mode_4} {label}: unexpected error on poll 1: {e}"));
            assert!(
                matches!(p1, armd::driver::TorqueProgress::Pending { .. }),
                "already_mode_4={already_mode_4} {label}: must stay Pending while queue is not drained, got {p1:?}"
            );
            let log1 = bus.tx_log();
            assert!(
                !log1.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE),
                "already_mode_4={already_mode_4} {label}: wrote CTRL_MODE before queue drained: {log1:?}"
            );
            assert!(
                j7_commands(&log1).is_empty(),
                "already_mode_4={already_mode_4} {label}: sent 0x307 hold before queue drained: {log1:?}"
            );
            assert!(
                !log1.iter().any(|f| f.data == damiao::CMD_ENABLE),
                "already_mode_4={already_mode_4} {label}: sent CMD_ENABLE before queue drained: {log1:?}"
            );

            // Poll 2: dequeues frame 65 (fault / motion) and hits empty queue -> MUST fail closed
            // and report the fault / motion!
            clock.advance(Duration::from_millis(1));
            let err = d
                .poll_torque(clock.now() + Duration::from_millis(5))
                .expect_err(&format!("already_mode_4={already_mode_4} {label}: queued unsafe J7 reply must veto"))
                .to_string();
            assert!(
                err.contains(expect_substr),
                "already_mode_4={already_mode_4} {label}: expected '{expect_substr}' in error, got: {err}"
            );
            let log2 = bus.tx_log();
            assert!(!log2.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
            assert!(j7_commands(&log2).is_empty());
            assert!(!log2.iter().any(|f| f.data == damiao::CMD_ENABLE));
            assert!(!d.is_enabled());
        }
    }

    // 2. Intervening fault across a small budgeted poll (max_rx_frames = 4) cannot be masked by
    //    a trailing benign stationary J7 frame queued behind it.
    for already_mode_4 in [false, true] {
        let (mut d, bus, clock, _wake) = drive_to_active_refresh(already_mode_4);
        clock.advance(Duration::from_millis(2));
        bus.with(|s| {
            s.motors[J7].mute_feedback = false;
            s.motors[J7].v = 0.0;
            s.motors[J7].state_override = None;
            let safe_j7 = s.motors[J7].feedback_frame();
            let filler = s.motors[0].feedback_frame();
            s.motors[J7].state_override = Some(0x08);
            let fault_j7 = s.motors[J7].feedback_frame();
            s.motors[J7].state_override = None;
            let trailing_safe_j7 = s.motors[J7].feedback_frame();
            // Poll 1 (budget 4) reads: safe_j7, filler, filler, fault_j7; trailing_safe_j7 stays queued.
            s.rx.push_back(safe_j7);
            s.rx.push_back(filler);
            s.rx.push_back(filler);
            s.rx.push_back(fault_j7);
            s.rx.push_back(trailing_safe_j7);
        });
        let err = d
            .poll_torque_budgeted(clock.now() + Duration::from_millis(5), 4)
            .expect_err(&format!("already_mode_4={already_mode_4}: intervening fault must veto immediately"))
            .to_string();
        assert!(err.contains("status 8"), "already_mode_4={already_mode_4}: expected fault status 8, got: {err}");
        let log = bus.tx_log();
        assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
        assert!(j7_commands(&log).is_empty());
        assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE));
        assert!(!d.is_enabled());
    }

    // 3. Stationary reply followed by an un-drained backlog that never reaches empty before the
    //    50 ms deadline -> stays Pending before deadline, then fails closed at the deadline.
    for already_mode_4 in [false, true] {
        let (mut d, bus, clock, wake) = drive_to_active_refresh(already_mode_4);
        clock.advance(Duration::from_millis(2));
        let filler = bus.with(|s| {
            s.motors[J7].mute_feedback = false;
            let safe_j7 = s.motors[J7].feedback_frame();
            let filler = s.motors[0].feedback_frame();
            s.rx.push_back(safe_j7);
            for _ in 0..150 {
                s.rx.push_back(filler);
            }
            filler
        });
        let p1 = d.poll_torque(clock.now() + Duration::from_millis(5)).unwrap();
        assert!(matches!(p1, armd::driver::TorqueProgress::Pending { .. }));
        // Advance to deadline while keeping the RX queue flooded beyond 64 frames.
        bus.with(|s| {
            for _ in 0..100 {
                s.rx.push_back(filler);
            }
        });
        clock.advance(wake.saturating_duration_since(clock.now()));
        let err = d
            .poll_torque(clock.now() + Duration::from_millis(5))
            .expect_err(&format!("already_mode_4={already_mode_4}: undrained refresh at deadline must fail closed"))
            .to_string();
        assert!(!err.is_empty());
        let log = bus.tx_log();
        assert!(!log.iter().any(|f| f.id == 0x7FF && f.data[2] == damiao::REG_WRITE));
        assert!(j7_commands(&log).is_empty());
        assert!(!log.iter().any(|f| f.data == damiao::CMD_ENABLE));
        assert!(!d.is_enabled());
    }
}

/// Major 1 regression: driving the driver clock across 100 ms specifically between the entry
/// freshness gate (`check_pos_force_freshness_for_tx`) and staging (`pending_target_cmds_checked`)
/// MUST NOT abort the arm batch with `PosForceTargetUnavailable` in EITHER motion
/// (`write_joint_targets_bounded`) or stopped-hold (`write_estop_hold_bounded`); it must skip
/// only J7, send healthy J1–J6 frames, request a J7 `0xCC` refresh, and report `Stale`.
#[test]
fn pos_force_crossing_100ms_between_entry_and_staging_skips_j7_in_motion_and_hold() {
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::Arc;
    use std::time::Instant;
    use armd::driver::{PosForceTxStatus, TxBatchOutcome};
    use armd::transport::{CanTransport, DriverClock, TransportError};

    struct LeapOnNthNowClock {
        inner: MockClock,
        armed: AtomicBool,
        target_call: AtomicUsize,
        calls: AtomicUsize,
        jump: Duration,
    }
    impl DriverClock for LeapOnNthNowClock {
        fn clock_id(&self) -> u64 {
            self.inner.clock_id()
        }
        fn now(&self) -> Instant {
            if self.armed.load(Ordering::SeqCst) {
                let n = self.calls.fetch_add(1, Ordering::SeqCst) + 1;
                if n == self.target_call.load(Ordering::SeqCst) {
                    self.inner.advance(self.jump);
                }
            }
            self.inner.now()
        }
        fn sleep(&self, dur: Duration) {
            self.inner.sleep(dur);
        }
        fn yield_now(&self) {
            self.inner.yield_now();
        }
    }

    #[derive(Clone)]
    struct LeapBus {
        inner: FakeBus,
        clock: Arc<LeapOnNthNowClock>,
    }
    impl CanTransport for LeapBus {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            self.inner.transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
        fn flush_is_noop(&self) -> bool {
            self.inner.flush_is_noop()
        }
        fn supports_nonblocking_rt(&self) -> bool {
            self.inner.supports_nonblocking_rt()
        }
        fn supports_bounded_flush(&self) -> bool {
            self.inner.supports_bounded_flush()
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone())
        }
    }

    for is_hold in [false, true] {
        // Sweep the clock jump across every `now()` call from entry through staging & drain so
        // crossing 100 ms between entry and staging (and mid-staging / mid-drain) is covered.
        for jump_on_call in 1..=6usize {
            let base_clock = MockClock::new();
            let raw_bus = FakeBus::with_clock(&b601_limits(), base_clock.clone());
            raw_bus.with(|s| {
                for (i, m) in s.motors.iter_mut().enumerate() {
                    m.q = 0.1 * i as f32;
                }
                s.motors[J7].q = -1.0;
                s.immediate_replies = true;
            });
            let leap_clock = Arc::new(LeapOnNthNowClock {
                inner: base_clock.clone(),
                armed: AtomicBool::new(false),
                target_call: AtomicUsize::new(jump_on_call),
                calls: AtomicUsize::new(0),
                jump: Duration::from_millis(5),
            });
            let bus = LeapBus { inner: raw_bus.clone(), clock: leap_clock.clone() };
            let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
                .with_joint_limits(b601_limits())
                .unwrap()
                .with_gripper_pos_force(pf())
                .unwrap();
            d.read_joint_states().unwrap();
            raw_bus.with(|s| s.push_all_feedback());
            d.read_joint_states().unwrap();
            d.check_mapping_ranges();
            d.set_torque(true).expect("enable");

            // Keep J1–J6 fresh (queue_bound <= 10 ms) while parking J7 at 98 ms (still <= 100 ms!).
            raw_bus.with(|s| {
                s.immediate_replies = false;
                s.motors[J7].mute_feedback = true;
            });
            base_clock.advance(Duration::from_millis(88));
            raw_bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            d.read_joint_states().unwrap();
            base_clock.advance(Duration::from_millis(10));
            raw_bus.with(|s| for i in 0..6 { s.push_feedback(i); });
            d.read_joint_states().unwrap();
            // Now J7 age = 98 ms (passes entry gate!), J1–J6 age = 0 ms (queue_bound = 10 ms).
            assert!(d.pos_force_feedback_fresh(), "J7 must start fresh at 98 ms");

            raw_bus.clear_log();
            d.begin_tx_tick();
            leap_clock.calls.store(0, Ordering::SeqCst);
            leap_clock.armed.store(true, Ordering::SeqCst);
            let ts = targets(-1.2);
            let res = if is_hold {
                d.write_estop_hold_bounded(&ts)
            } else {
                d.write_joint_targets_bounded(&ts)
            };
            leap_clock.armed.store(false, Ordering::SeqCst);
            assert!(
                leap_clock.calls.load(Ordering::SeqCst) >= jump_on_call,
                "is_hold={is_hold} jump_on_call={jump_on_call}: jump must have fired"
            );
            assert_eq!(
                res.unwrap_or_else(|e| panic!("is_hold={is_hold} jump={jump_on_call}: must skip J7 cleanly, not fail: {e:?}")),
                TxBatchOutcome::Complete,
                "is_hold={is_hold} jump={jump_on_call}: healthy arm batch must complete"
            );
            assert!(
                matches!(d.take_last_pos_force_tx_status(), PosForceTxStatus::Stale { joint: J7, .. }),
                "is_hold={is_hold} jump={jump_on_call}: expected PosForceTxStatus::Stale for J7"
            );
            let log = raw_bus.tx_log();
            let j7_cmds = j7_commands(&log);
            assert_eq!(
                j7_cmds.len(),
                1,
                "is_hold={is_hold} jump={jump_on_call}: expected 1 0x307 freeze frame: {log:?}"
            );
            assert_eq!(j7_cmds[0].id, 0x307);
            let fpos = f32::from_le_bytes(j7_cmds[0].data[0..4].try_into().unwrap());
            let fvel = u16::from_le_bytes([j7_cmds[0].data[4], j7_cmds[0].data[5]]);
            let fcur = u16::from_le_bytes([j7_cmds[0].data[6], j7_cmds[0].data[7]]);
            assert!(
                (fpos - (-1.0)).abs() < 1e-3,
                "is_hold={is_hold} jump={jump_on_call}: freeze pos={fpos} must hold last fresh -1.0 (not -1.2)"
            );
            assert_eq!(fvel, 0, "is_hold={is_hold} jump={jump_on_call}: freeze vel_raw must be 0");
            assert_eq!(fcur, RAW);
            assert!(
                log.iter().any(|f| f.id == 0x7FF && f.data[0] == 7 && f.data[2] == 0xCC),
                "is_hold={is_hold} jump={jump_on_call}: expected J7 0xCC refresh: {log:?}"
            );
            for id in 1u32..=6 {
                assert!(
                    log.iter().any(|f| f.id == 0x100 + id),
                    "is_hold={is_hold} jump={jump_on_call}: J{id} frame missing: {log:?}"
                );
            }
        }
    }
}

/// Blocker 2 driver unit regression: `pos_force_feedback_fresh()` resolves the configured J7
/// independently of `pos_force_verified` or active TX mode (disabled/unverified, unknown mode,
/// MIT mode) and enforces the inclusive `<= 100 ms` receive + queue-bound + finite-position check.
#[test]
fn pos_force_feedback_fresh_fail_closed_across_unverified_unknown_mode_and_100ms_boundary() {
    let (mut d, bus, clock) = rig(true);
    let mut arm_joints = [0usize; armd::rt_core::mailbox::MAX_DOF];
    for i in 0..6 {
        arm_joints[i] = i;
    }
    let mut rest_positions = [0.0f32; armd::rt_core::mailbox::MAX_DOF];
    for i in 0..6 {
        rest_positions[i] = 0.1 * i as f32;
    }
    rest_positions[J7] = -1.0;
    d.set_stopped_disable_gate(armd::driver::StoppedDisableGate {
        safety_stopped: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions,
        rest_pose_tolerance_rad: 0.05,
    });
    bus.with(|s| s.immediate_replies = true);
    d.set_torque(true).expect("enable pos-force");

    // 1. Inclusive 100 ms boundary: exact 100 ms -> true; 101 ms -> false.
    bus.with(|s| s.push_all_feedback());
    d.read_joint_states().unwrap();
    d.read_joint_states().unwrap();
    clock.advance(Duration::from_millis(100));
    assert!(d.pos_force_feedback_fresh(), "exact 100 ms age must be fresh (inclusive)");
    clock.advance(Duration::from_millis(1));
    assert!(!d.pos_force_feedback_fresh(), "101 ms age must be stale");

    // 2. Disabled / unverified mode (`set_torque(false)`): J7 aged 150 ms (still <= 250 ms
    //    `is_feedback_valid`) MUST still report `pos_force_feedback_fresh() == false`.
    for step in 0..3 {
        if step > 0 {
            clock.advance(Duration::from_millis(11));
        }
        bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
    }
    d.set_torque(false).expect("disable torque");
    bus.with(|s| s.motors[J7].mute_feedback = true);
    clock.advance(Duration::from_millis(140));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    d.read_joint_states().unwrap();
    clock.advance(Duration::from_millis(10));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    d.read_joint_states().unwrap();
    assert!(d.is_feedback_valid(), "J7 at 150 ms is still within 250 ms general feedback validity");
    assert!(
        !d.pos_force_feedback_fresh(),
        "disabled/unverified J7 at 150 ms must NOT bypass 100 ms freshness check"
    );

    // 3. Unknown J7 mode (`joint_modes[6] = None` after dropped CTRL_MODE write reply):
    //    J7 aged 150 ms MUST still report `pos_force_feedback_fresh() == false`.
    bus.with(|s| {
        s.motors[J7].mute_feedback = false;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();
    d.read_joint_states().unwrap();
    d.set_torque(true).expect("re-enable");
    bus.with(|s| s.motors[J7].no_write_ack = true);
    let mut modes = vec![armd::driver::JointMode::Position; 7];
    modes[J7] = armd::driver::JointMode::Mit;
    let holds = targets(-1.0);
    let _ = d.set_joint_modes(&modes, &holds);
    bus.with(|s| {
        s.motors[J7].no_write_ack = false;
        s.motors[J7].mute_feedback = true;
    });
    assert!(d.joint_modes_uncertain(), "J7 mode must now be unknown");
    clock.advance(Duration::from_millis(140));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    d.read_joint_states().unwrap();
    clock.advance(Duration::from_millis(10));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    d.read_joint_states().unwrap();
    assert!(d.is_feedback_valid());
    assert!(
        !d.pos_force_feedback_fresh(),
        "unknown-mode J7 at 150 ms must NOT bypass 100 ms freshness check"
    );
    // Fresh J7 reply (<= 100 ms) restores freshness even while mode is unknown.
    bus.with(|s| {
        s.motors[J7].mute_feedback = false;
        s.push_all_feedback();
    });
    d.read_joint_states().unwrap();
    assert!(d.pos_force_feedback_fresh(), "fresh <= 100 ms J7 must satisfy pos_force_feedback_fresh");
}

/// R2 Blocker 1 regression:
/// - A J7-only carried-over frame parked at exact 100 ms whose FIFO age also crosses `frame_max_age`
///   (45 ms) MUST NOT be counted as FIFO `Expired` (`CAN_TX_STALLED`) even when the clock crosses
///   100 ms on any `now()` call during preflight, mid-drain, or post-flush cleanup (shared single
///   clock sample at each cleanup boundary).
/// - Negative control: a carried-over J1–J6 frame aged past 45 ms STILL returns `TxBatchOutcome::Expired`.
#[test]
fn pos_force_carryover_j7_at_100ms_boundary_never_counted_as_fifo_expired() {
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::Arc;
    use std::time::Instant;
    use armd::driver::{PosForceTxStatus, TxBatchOutcome, TxBudget};
    use armd::transport::{CanTransport, DriverClock, TransportError};

    struct LeapOnNthNowClock {
        inner: MockClock,
        armed: AtomicBool,
        target_call: AtomicUsize,
        calls: AtomicUsize,
        jump: Duration,
    }
    impl DriverClock for LeapOnNthNowClock {
        fn clock_id(&self) -> u64 {
            self.inner.clock_id()
        }
        fn now(&self) -> Instant {
            if self.armed.load(Ordering::SeqCst) {
                let n = self.calls.fetch_add(1, Ordering::SeqCst) + 1;
                if n == self.target_call.load(Ordering::SeqCst) {
                    self.inner.advance(self.jump);
                }
            }
            self.inner.now()
        }
        fn sleep(&self, dur: Duration) {
            self.inner.sleep(dur);
        }
        fn yield_now(&self) {
            self.inner.yield_now();
        }
    }

    #[derive(Clone)]
    struct LeapBus {
        inner: FakeBus,
        clock: Arc<LeapOnNthNowClock>,
    }
    impl CanTransport for LeapBus {
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            self.inner.transmit(frame)
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.inner.receive()
        }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
            self.inner.receive_timestamped()
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            self.inner.flush()
        }
        fn flush_is_noop(&self) -> bool {
            self.inner.flush_is_noop()
        }
        fn supports_nonblocking_rt(&self) -> bool {
            self.inner.supports_nonblocking_rt()
        }
        fn supports_bounded_flush(&self) -> bool {
            self.inner.supports_bounded_flush()
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone())
        }
    }

    // 1. J7-only carry-over parked at exact 100 ms (and queued_age = 44 ms), jumping +2 ms across
    //    both 100 ms freshness and 45 ms FIFO expiry on EVERY `now()` call (1..=8): MUST NEVER
    //    return `TxBatchOutcome::Expired`!
    for jump_on_call in 1..=8usize {
        let base_clock = MockClock::new();
        let raw_bus = FakeBus::with_clock(&b601_limits(), base_clock.clone());
        raw_bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = 0.1 * i as f32;
            }
            s.motors[J7].q = -1.0;
            s.immediate_replies = true;
        });
        let leap_clock = Arc::new(LeapOnNthNowClock {
            inner: base_clock.clone(),
            armed: AtomicBool::new(false),
            target_call: AtomicUsize::new(jump_on_call),
            calls: AtomicUsize::new(0),
            jump: Duration::from_millis(2),
        });
        let bus = LeapBus { inner: raw_bus.clone(), clock: leap_clock.clone() };
        let b6 = TxBudget {
            max_frames: 6,
            max_duration: Duration::from_millis(10),
            frame_max_age: Duration::from_millis(45),
        };
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits())
            .unwrap()
            .with_gripper_pos_force(pf())
            .unwrap()
            .with_tx_budget(TxBudget { max_frames: 16, ..b6 });
        d.read_joint_states().unwrap();
        raw_bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        d.set_torque(true).expect("enable");
        d.set_tx_budget(b6);
        // Establish fresh empty-RX boundary + J1-J7 samples at t = 0 right after enable handshake.
        d.read_joint_states().unwrap();
        raw_bus.with(|s| {
            s.immediate_replies = false;
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();
        raw_bus.with(|s| s.motors[J7].mute_feedback = true);

        // Advance 56 ms (keeping J1-J6 fresh), then emit batch with budget=6 -> J1-J6 send, ONLY J7 deferred!
        base_clock.advance(Duration::from_millis(56));
        raw_bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        d.read_joint_states().unwrap();
        d.begin_tx_tick();
        assert_eq!(
            d.write_joint_targets_bounded(&targets(-1.1)).unwrap(),
            TxBatchOutcome::Deferred { pending: 1 }
        );
        // Advance 44 ms more -> J7 feedback age = exact 100 ms, carried-over J7 queue age = 44 ms (< 45 ms).
        base_clock.advance(Duration::from_millis(44));
        raw_bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        d.read_joint_states().unwrap();
        assert!(d.pos_force_feedback_fresh(), "J7 starts at exact 100 ms");

        raw_bus.clear_log();
        d.begin_tx_tick();
        leap_clock.calls.store(0, Ordering::SeqCst);
        leap_clock.armed.store(true, Ordering::SeqCst);
        let outcome = d
            .write_joint_targets_bounded(&targets(-1.2))
            .unwrap_or_else(|e| panic!("jump={jump_on_call}: unexpected error {e:?}"));
        leap_clock.armed.store(false, Ordering::SeqCst);
        assert!(
            !matches!(outcome, TxBatchOutcome::Expired { .. }),
            "jump={jump_on_call}: J7-only carry-over crossing 100 ms must NEVER return Expired, got {outcome:?}"
        );
        assert!(
            matches!(d.take_last_pos_force_tx_status(), PosForceTxStatus::Stale { joint: J7, .. }),
            "jump={jump_on_call}: expected Stale status for J7"
        );
        // Under `max_frames = 6`, budget reservation emits J7's freeze frame immediately (deferring
        // 1 arm joint); if J7 itself was deferred on the first pass, draining completes it cleanly.
        if matches!(outcome, TxBatchOutcome::Deferred { pending: 1 })
            && j7_commands(&raw_bus.tx_log()).is_empty()
        {
            d.begin_tx_tick();
            let drain = d.drain_pending_tx().unwrap();
            assert_eq!(drain, TxBatchOutcome::Complete, "jump={jump_on_call}: freeze frame must drain cleanly");
        }
        let j7_cmds = j7_commands(&raw_bus.tx_log());
        assert_eq!(
            j7_cmds.len(),
            1,
            "jump={jump_on_call}: expected 1 0x307 freeze frame instead of stale target: {j7_cmds:?}"
        );
        let fpos = f32::from_le_bytes(j7_cmds[0].data[0..4].try_into().unwrap());
        let fvel = u16::from_le_bytes([j7_cmds[0].data[4], j7_cmds[0].data[5]]);
        let fcur = u16::from_le_bytes([j7_cmds[0].data[6], j7_cmds[0].data[7]]);
        assert!((fpos - (-1.0)).abs() < 1e-3, "jump={jump_on_call}: freeze pos={fpos} != -1.0");
        assert_eq!(fvel, 0, "jump={jump_on_call}: freeze vel_raw must be 0");
        assert_eq!(fcur, RAW);
    }

    // 1b. True J7 carry-over at index 0 (no intermediate recovery write wiping `pending_tx`),
    //     parked at exact 100 ms feedback age and 44 ms queue age, jumping +2 ms on EVERY `now()`
    //     call (1..=8): converts in-place to `PosForceFreeze` (NEVER `Expired`) and emits the
    //     exact 0x307 freeze frame on that very tick!
    for jump_on_call in 1..=8usize {
        let base_clock = MockClock::new();
        let raw_bus = FakeBus::with_clock(&b601_limits(), base_clock.clone());
        raw_bus.with(|s| {
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = 0.1 * i as f32;
            }
            s.motors[J7].q = -1.0;
            s.immediate_replies = true;
        });
        let leap_clock = Arc::new(LeapOnNthNowClock {
            inner: base_clock.clone(),
            armed: AtomicBool::new(false),
            target_call: AtomicUsize::new(jump_on_call),
            calls: AtomicUsize::new(0),
            jump: Duration::from_millis(2),
        });
        let bus = LeapBus { inner: raw_bus.clone(), clock: leap_clock.clone() };
        let b6 = TxBudget {
            max_frames: 6,
            max_duration: Duration::from_millis(10),
            frame_max_age: Duration::from_millis(45),
        };
        let mut d = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits())
            .unwrap()
            .with_gripper_pos_force(pf())
            .unwrap()
            .with_tx_budget(TxBudget { max_frames: 16, ..b6 });
        d.read_joint_states().unwrap();
        raw_bus.with(|s| s.push_all_feedback());
        d.read_joint_states().unwrap();
        d.check_mapping_ranges();
        d.set_torque(true).expect("enable");
        d.set_tx_budget(b6);
        d.read_joint_states().unwrap();
        raw_bus.with(|s| {
            s.immediate_replies = false;
            s.push_all_feedback();
        });
        d.read_joint_states().unwrap();
        raw_bus.with(|s| s.motors[J7].mute_feedback = true);

        base_clock.advance(Duration::from_millis(56));
        raw_bus.with(|s| for i in 0..6 { s.push_feedback(i); });
        d.read_joint_states().unwrap();
        d.begin_tx_tick();
        assert_eq!(
            d.write_joint_targets_bounded(&targets(-1.1)).unwrap(),
            TxBatchOutcome::Deferred { pending: 1 }
        );
        // Advance 44 ms WITHOUT `read_joint_states()` so carried-over J7 stays at index 0
        // (`queued_age = 44 ms`, `j7_age = 100 ms`).
        base_clock.advance(Duration::from_millis(44));
        assert!(d.pos_force_feedback_fresh(), "carryover jump={jump_on_call}: J7 starts at exact 100 ms");

        raw_bus.clear_log();
        d.begin_tx_tick();
        leap_clock.calls.store(0, Ordering::SeqCst);
        leap_clock.armed.store(true, Ordering::SeqCst);
        let outcome = d
            .write_joint_targets_bounded(&targets(-1.2))
            .unwrap_or_else(|e| panic!("carryover jump={jump_on_call}: unexpected error {e:?}"));
        leap_clock.armed.store(false, Ordering::SeqCst);
        assert!(
            !matches!(outcome, TxBatchOutcome::Expired { .. }),
            "carryover jump={jump_on_call}: J7 carry-over crossing 100 ms + 45 ms must NEVER return Expired, got {outcome:?}"
        );
        let j7_cmds = j7_commands(&raw_bus.tx_log());
        assert_eq!(
            j7_cmds.len(),
            1,
            "carryover jump={jump_on_call}: expected immediate 0x307 freeze frame at index 0: {j7_cmds:?}"
        );
        let fpos = f32::from_le_bytes(j7_cmds[0].data[0..4].try_into().unwrap());
        let fvel = u16::from_le_bytes([j7_cmds[0].data[4], j7_cmds[0].data[5]]);
        let fcur = u16::from_le_bytes([j7_cmds[0].data[6], j7_cmds[0].data[7]]);
        assert!((fpos - (-1.0)).abs() < 1e-3, "carryover jump={jump_on_call}: freeze pos={fpos} != -1.0");
        assert_eq!(fvel, 0, "carryover jump={jump_on_call}: freeze vel_raw must be 0");
        assert_eq!(fcur, RAW);
        assert!(
            matches!(d.take_last_pos_force_tx_status(), PosForceTxStatus::Stale { joint: J7, .. }),
            "carryover jump={jump_on_call}: expected Stale status for J7"
        );
    }

    // 2. Negative control: an expired J1–J6 carry-over frame (> 45 ms) alongside stale J7 MUST
    //    still return `TxBatchOutcome::Expired { dropped: 1, pending: 0 }`.
    let (mut d, bus, clock) = rig(true);
    bus.with(|s| s.immediate_replies = true);
    d.set_torque(true).expect("enable");
    d = d.with_tx_budget(TxBudget {
        max_frames: 5,
        max_duration: Duration::from_millis(10),
        frame_max_age: Duration::from_millis(45),
    });
    bus.with(|s| {
        s.immediate_replies = false;
        s.motors[J7].mute_feedback = true;
    });
    d.begin_tx_tick();
    // Budget 5 -> sends J1-J5, defers J6 + J7.
    assert_eq!(
        d.write_joint_targets_bounded(&targets(-1.1)).unwrap(),
        TxBatchOutcome::Deferred { pending: 2 }
    );
    clock.advance(Duration::from_millis(105));
    bus.with(|s| for i in 0..6 { s.push_feedback(i); });
    d.read_joint_states().unwrap();
    d.begin_tx_tick();
    assert_eq!(
        d.write_joint_targets_bounded(&targets(-1.2)).unwrap(),
        TxBatchOutcome::Expired { dropped: 1, pending: 0 },
        "stale J7 is dropped by freshness gate, while expired J6 MUST still return Expired"
    );
}

/// I16 Item 2: Calibration close at raw 29 must be quantized ONCE and sent on CAN 0x307 as
/// raw 29 (never double-floored raw 29 -> 0.29_f64 -> raw 28).
#[tokio::test]
async fn calibration_close_at_raw_29_is_sent_as_raw_29() {
    use std::sync::Arc;
    use armd::transport::{CanTransport, DriverClock, TransportError};

    const DT: f64 = 0.02;

    #[derive(Clone)]
    struct RateLimitedBus {
        inner: FakeBus,
        dt: f32,
    }

    impl CanTransport for RateLimitedBus {
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { self.inner.clock() }
        fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
            let prev_q = self.inner.with(|s| s.motors[J7].q);
            self.inner.transmit(frame)?;
            if frame.id == 0x307 || frame.id == 0x107 {
                self.inner.with(|s| {
                    let m = &mut s.motors[J7];
                    if !m.enabled { return; }
                    let target_p = f32::from_le_bytes([frame.data[0], frame.data[1], frame.data[2], frame.data[3]]);
                    let wire_v = if frame.id == 0x307 {
                        f32::from(u16::from_le_bytes([frame.data[4], frame.data[5]])) * 0.01
                    } else {
                        f32::from_le_bytes([frame.data[4], frame.data[5], frame.data[6], frame.data[7]]).abs()
                    };
                    let max_step = wire_v * self.dt;
                    let delta = (target_p - prev_q).clamp(-max_step, max_step);
                    let next_q = prev_q + delta;
                    m.q = next_q;
                    m.v = (next_q - prev_q) / self.dt;
                    let updated = m.feedback_frame();
                    if let Some(last) = s.pending.back_mut().filter(|f| f.id == updated.id) {
                        *last = updated;
                    } else if let Some(last) = s.rx.back_mut().filter(|f| f.id == updated.id) {
                        *last = updated;
                    }
                });
            }
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> { self.inner.receive() }
        fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> { self.inner.receive_timestamped() }
        fn flush(&mut self) -> Result<(), TransportError> { self.inner.flush() }
    }

    // Check both speed-limiting sources that quantize to raw 29:
    // (a) damiao_gripper.close_speed_rad_s = 0.299 (policy 0.30)
    // (b) gripper_policy.close_speed_rad_s = 0.295 (damiao 0.30)
    // (c) wire_speed_f32(29) exact boundary
    for (label, damiao_speed, policy_speed) in [
        ("damiao_0.299", 0.299_f32, 0.30_f32),
        ("policy_0.295", 0.30_f32, 0.295_f32),
        ("wire_29", DamiaoGripperDrive::wire_speed_f32(29), 0.30_f32),
    ] {
        assert_eq!(DamiaoGripperDrive::quantize_vel_raw(damiao_speed.min(policy_speed)), 29, "{label}");
        // Demonstrate the raw 29 -> 0.29_f64 -> 28 IEEE-754 floor trap that used to occur.
        assert_eq!(DamiaoGripperDrive::quantize_vel_raw_f64(29.0 / 100.0), 28);

        let clock = MockClock::new();
        let inner_bus = FakeBus::with_clock(&b601_limits(), clock.clone());
        inner_bus.with(|s| {
            s.immediate_replies = true;
            for (i, m) in s.motors.iter_mut().enumerate() {
                m.q = if i == J7 { -5.4 } else { 0.0 };
            }
        });
        let bus = RateLimitedBus { inner: inner_bus.clone(), dt: DT as f32 };
        let d = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2, 3, 4, 5, 6, 7])
            .with_joint_limits(b601_limits()).unwrap()
            .with_gripper_pos_force(GripperPosForce { close_speed_rad_s: damiao_speed, ..pf() }).unwrap();

        let mut cfg = ArmConfig::rebot_dm();
        cfg.gripper_policy.as_mut().unwrap().close_speed_rad_s = Some(policy_speed);
        cfg.damiao_gripper = Some(DamiaoGripperDrive {
            close_speed_rad_s: damiao_speed,
            ..DamiaoGripperDrive::rebot_dm()
        });
        let sup = Arc::new(armd::ArmSupervisor::new(cfg));
        sup.set_driver(Box::new(d)).await;
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            inner.follower = Some("damiao".into());
            inner.tick(DT);
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            armd::SupervisorInner::enable_torque(admitted).unwrap();
            clock.advance(Duration::from_millis(20));
            inner.tick(DT);
            assert!((inner.effective_planned_close_speed() - 0.29).abs() < 1e-12, "{label}");
        }

        let (cal_id, _) = armd::gripper_calib::start_calibration(&sup, sup.capture_admission_stamp()).await.unwrap();
        // Wait for the calibration orchestrator to install stroke 1 (closing to 5 % open).
        let mut installed_raw = None;
        for _ in 0..100 {
            {
                let inner = sup.inner().read().await;
                if let Some(armd::motion::Reference::Gripper(gm)) = inner.active_trajectory.as_ref().map(|a| &a.reference) {
                    installed_raw = gm.planned_vel_raw;
                    assert_eq!(gm.planned_speed, 0.29, "{label}: planned_speed");
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert_eq!(installed_raw, Some(29), "{label}: calibration close stroke double-quantized");

        inner_bus.clear_log();
        let mut max_vel_raw = 0u16;
        let mut saw_29 = false;
        let mut frames_checked = 0usize;
        // Step through acceleration + cruise of stroke 1 (~1.5 s = 75 ticks).
        for _ in 0..80 {
            inner_bus.clear_log();
            clock.advance(Duration::from_millis(20));
            {
                let mut inner = sup.inner().write().await;
                inner.tick(DT);
            }
            for f in j7_commands(&inner_bus.tx_log()) {
                assert_eq!(f.id, 0x307, "{label}");
                let vel_raw = u16::from_le_bytes([f.data[4], f.data[5]]);
                assert!((1..=29).contains(&vel_raw), "{label}: vel_raw={vel_raw} out of 1..=29");
                max_vel_raw = max_vel_raw.max(vel_raw);
                if vel_raw == 29 { saw_29 = true; }
                frames_checked += 1;
            }
        }
        assert!(frames_checked > 0, "{label}: no 0x307 frames emitted");
        assert!(saw_29 && max_vel_raw == 29, "{label}: expected cruise vel_raw 29, got max {max_vel_raw}");

        // Cleanly cancel the calibration orchestrator before next case.
        {
            let mut inner = sup.inner().write().await;
            assert_eq!(inner.macro_run.as_ref().map(|m| m.id), Some(cal_id));
            inner.request_macro_stop();
        }
        tokio::time::sleep(Duration::from_millis(30)).await;
    }
}
