
#[test]
fn a7_grasp_select_phase_b_capability_and_macro_hook() {
    // Phase B capability gating: 6-DOF rebot_dm advertises grasp_select_exec; 5-DOF does not.
    let dm_caps = armd::model::Capabilities::from_config(&ArmConfig::rebot_dm());
    assert!(dm_caps.grasp_select && dm_caps.grasp_select_exec);
    let so101 = armd::tool::baseline_arm_config_for_robot("so101").unwrap();
    let so_caps = armd::model::Capabilities::from_config(&so101);
    assert!(!so_caps.grasp_select && !so_caps.grasp_select_exec);

    // Phase B hook: ExecutionPlan -> SelectedGraspMacro installs cleanly as an A7 BeginMacro!
    let (mut fx, mut b, _clock, _stop) = fixture();
    let input = fx.core.plan_input_tcp().unwrap();
    let start_tcp = armd::motion::start_pose(&input);
    let plan = armd::grasp_select::ExecutionPlan {
        pregrasp: start_tcp,
        insertion_dir: [0.0, 0.0, -1.0],
        insertion_m: 0.05,
        grasp: armd::kinematics::Pose::new(
            start_tcp.r,
            [start_tcp.p[0], start_tcp.p[1], start_tcp.p[2] - 0.05],
        ),
        separation: start_tcp,
        lift: armd::kinematics::Pose::new(
            start_tcp.r,
            [start_tcp.p[0], start_tcp.p[1], start_tcp.p[2] + 0.05],
        ),
        jaw_opening_m: 0.06,
        chord_width_m: 0.03,
        q_pregrasp: input.q0,
        q_grasp: input.q0,
        q_lift: input.q0,
    };
    let mut max_res = [0.0f32; MAX_DOF];
    max_res[1] = 2.0;
    let guard = ContactGuard {
        max_residual_nm: max_res,
        stop_code: None,
    };
    let macro_plan = plan
        .into_macro_plan(
            BOOT,
            &fx.core.commanded_positions,
            fx.now() + Duration::from_secs(30),
            Some("phase_b_test"),
            Some(guard),
        )
        .unwrap();
    assert_eq!(macro_plan.begin.kind, MacroKind::Grasp);
    assert_eq!(macro_plan.steps.len(), 6);
    assert!(matches!(
        macro_plan.steps[2],
        armd::grasp_select::SelectedMacroStep::MoveTcp {
            phase: "insert",
            contact: Some(g),
            ..
        } if g == guard
    ));

    // Install the generated BeginMacroSpec on ReleaseFixture!
    let r = b
        .submit(
            ClientId(1),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(macro_plan.begin)),
        )
        .unwrap();
    assert!(matches!(fx.step().command, Some((req, Ok(_))) if req == r));
    assert!(fx.active().is_some());
}

// ============================================================================
// Independent Review Coverage Tests (Blockers 1-3, Majors 1-15, Minors 1-2)
// ============================================================================

#[test]
fn review_b1_descent_rules_refuse_table_violation_on_direct_and_fitted_final_leg() {
    use armd::backlash::{DescentRules, Pre, Request as BacklashRequest};
    use armd::motion::{plan_cartesian_opts, resolve_goal_opts};
    use armd::rt_core::requests::actions::resolve_cartesian_legs_with_rules;

    let (fx, _b, _clock, _stop) = fixture();
    let snap = snap_of(&fx);
    let input = snap.plan_input_in(GoalFrame::Tcp).unwrap();
    let start_tcp = armd::motion::start_pose(&input);
    let goal_p = [start_tcp.p[0], start_tcp.p[1], start_tcp.p[2] - 0.04];
    let (goal, opts) = resolve_goal_opts(
        &input,
        &GoalSpec::Absolute {
            p: goal_p,
            r: None,
        },
    );
    let direct = plan_cartesian_opts(&input, goal, Speed::default(), opts).unwrap();
    let end_tcp_z = input
        .arm
        .fk_f32(direct.last_slice())
        .map(|e| armd::motion::end_to_tcp(&e, &input.tcp_offset).p[2])
        .unwrap();
    let start_tcp_z = start_tcp.p[2];
    assert!(end_tcp_z < start_tcp_z - 0.02);

    // 1) Direct path crossing DescentRules::table MUST be rejected with WorkspaceViolation
    //    (even when Pre::Off or Pre::Direct!).
    let bound_above_end = end_tcp_z + 0.015;
    let strict_rules = DescentRules {
        table: Some((vec![input.tcp_offset], bound_above_end)),
        ..DescentRules::tcp_at(input.tcp_offset)
    };
    let err_off = resolve_cartesian_legs_with_rules(
        &input,
        &snap.env.config.limits,
        direct.clone(),
        Pre::Off,
        None,
        Some(&strict_rules),
        false,
        false,
    )
    .expect_err("direct path descending below rules.table must be refused");
    assert!(
        matches!(err_off, armd::ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { .. })),
        "expected WorkspaceViolation, got {err_off:?}"
    );

    let err_direct = resolve_cartesian_legs_with_rules(
        &input,
        &snap.env.config.limits,
        direct.clone(),
        Pre::Direct("request".into()),
        None,
        Some(&strict_rules),
        false,
        false,
    )
    .expect_err("Pre::Direct fallback crossing rules.table must be refused");
    assert!(
        matches!(err_direct, armd::ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { .. })),
        "expected WorkspaceViolation, got {err_direct:?}"
    );

    // 2) Pre::Ready whose fitted final quintic violates table clearance:
    //    build a same-side plan, then construct a table bound that passes `direct` (start and end
    //    are both above `bound`), while a synthetic pre-target dips a tool point below `bound` on
    //    the fitted quintic leg -> selector MUST NOT return the violating quintic leg!
    let plan = snap
        .env
        .approach_plan("place_final", BacklashRequest::SameSide)
        .expect("same_side approach plan");
    let pre = armd::backlash::plan_cartesian_pre(
        &input,
        &direct,
        &plan,
        Some(&DescentRules::tcp_at(input.tcp_offset)),
        Speed::default(),
        opts,
    );
    let Pre::Ready(mut cp) = pre else {
        panic!("expected Pre::Ready for same_side test move, got {pre:?}");
    };
    // Perturb the final quintic target slightly downward in J2/J3 via a second tool corner
    // so `direct` stays above `bound` while the fitted quintic dips below `bound`.
    let corner_point = [0.0, 0.0, -0.05];
    let direct_min_z = direct
        .q
        .iter()
        .filter_map(|q| input.arm.fk_f32(q).map(|e| e.transform_point(&corner_point)[2]))
        .fold(f64::INFINITY, f64::min);
    // Make cp.path end at a joint config where corner_point is strictly lower than direct_min_z.
    let mut dipped_end = cp.path.last_slice().to_vec();
    dipped_end[1] += 0.25;
    let dipped_z = input
        .arm
        .fk_f32(&dipped_end)
        .map(|e| e.transform_point(&corner_point)[2])
        .unwrap();
    let bound = direct_min_z - 1e-4;
    if dipped_z < bound - 1e-4 {
        let mut last = [0.0f32; 7];
        last[..dipped_end.len()].copy_from_slice(&dipped_end);
        cp.path.q.push(last);
        cp.path.s.push(1.0);
        let rules_clear_direct = DescentRules {
            table: Some((vec![corner_point], bound)),
            ..DescentRules::tcp_at(input.tcp_offset)
        };
        let resolved = resolve_cartesian_legs_with_rules(
            &input,
            &snap.env.config.limits,
            direct.clone(),
            Pre::Ready(cp.clone()),
            Some(&plan),
            Some(&rules_clear_direct),
            false,
            false,
        )
        .expect("direct clears bound, so fallback should succeed with direct path");
        assert!(
            resolved.approach_leg.is_none(),
            "fitted final leg violating table bound must NOT be selected"
        );
        assert_eq!(
            resolved.outcome.as_ref().and_then(|o| o.approach.as_deref()),
            Some("direct")
        );
    }

    // 3) Pre::Ready whose fitted final leg fails AND direct ALSO violates rules.table -> WorkspaceViolation!
    let err_both = resolve_cartesian_legs_with_rules(
        &input,
        &snap.env.config.limits,
        direct,
        Pre::Ready(cp),
        Some(&plan),
        Some(&strict_rules),
        false,
        false,
    )
    .expect_err("when both fitted final leg and direct fallback cross rules.table, must refuse");
    assert!(
        matches!(err_both, armd::ArmError::Motion(armd::motion::MotionError::WorkspaceViolation { .. })),
        "expected WorkspaceViolation, got {err_both:?}"
    );
}

#[derive(Clone)]
struct RejectingBusDriver {
    q: Arc<Mutex<Vec<f32>>>,
    reject_writes: Arc<std::sync::atomic::AtomicBool>,
    last_written: Arc<Mutex<Vec<f32>>>,
    has_torque_feedback: bool,
    clock: VirtualClock,
}

impl RejectingBusDriver {
    fn new(init_q: &[f32], clock: VirtualClock) -> Self {
        Self {
            q: Arc::new(Mutex::new(init_q.to_vec())),
            reject_writes: Arc::new(std::sync::atomic::AtomicBool::new(false)),
            last_written: Arc::new(Mutex::new(init_q.to_vec())),
            has_torque_feedback: true,
            clock,
        }
    }
}

armd::memory_rt_ext!(RejectingBusDriver);

impl armd::driver::ArmDriver for RejectingBusDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: self.has_torque_feedback,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn clock_now(&self) -> Instant { self.clock.now() }
    fn enable_state(&self) -> armd::driver::EnableState { armd::driver::EnableState::Enabled }
    fn is_feedback_valid(&self) -> bool { true }
    fn feedback_all_within(&self, dof: usize, _max_age: Duration) -> bool {
        self.q.lock().unwrap().len() == dof
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(self.clock.now()); self.q.lock().unwrap().len()]
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        vec![10; self.q.lock().unwrap().len()]
    }
    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> {
        let q = self.q.lock().unwrap();
        Ok(q.iter()
            .map(|&p| armd::model::JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }
    fn write_joint_targets(&mut self, targets: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> {
        let pos: Vec<f32> = targets.iter().map(|t| t.position).collect();
        *self.last_written.lock().unwrap() = pos;
        Ok(())
    }
    fn write_joint_targets_bounded(
        &mut self,
        targets: &[armd::driver::JointTarget],
    ) -> Result<armd::driver::TxBatchOutcome, armd::driver::ArmDriverError> {
        let pos: Vec<f32> = targets.iter().map(|t| t.position).collect();
        *self.last_written.lock().unwrap() = pos;
        if self.reject_writes.load(std::sync::atomic::Ordering::SeqCst) {
            return Ok(armd::driver::TxBatchOutcome::Deferred { pending: 1 });
        }
        Ok(armd::driver::TxBatchOutcome::Complete)
    }
    fn set_torque(&mut self, _enable: bool) -> Result<(), armd::driver::ArmDriverError> { Ok(()) }
}

#[test]
fn review_b2_forced_finish_and_timeout_under_rejected_bus_holds_jaw_and_refuses_duplicates() {
    use std::sync::atomic::Ordering;

    let clock = VirtualClock::starting_at(Instant::now());
    let drv = RejectingBusDriver::new(&INSPECT, clock.clone());
    let mut inner = SupervisorInner::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    });
    inner.lease_enabled = false;
    inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv.clone())));
    inner.register_live_connection(1).unwrap();
    inner.commanded_positions = INSPECT.to_vec();
    inner.measured_positions = INSPECT.to_vec();
    inner.target_positions = INSPECT.to_vec();
    {
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
    }
    for _ in 0..3 {
        inner.tick(DT);
    }
    inner.register_live_connection(1).unwrap();
    inner.register_live_connection(2).unwrap();
    let (mut fx, mut b, _tw, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BOOT,
        Capacities {
            commands: 8,
            plans: 4,
            replies: 32,
        },
        clock.clone(),
    );

    // Part A: Explicit forced finish during active gripper close while bus rejects writes!
    let dl = fx.now() + DEFAULT_ACTION_DEADLINE;
    let r_begin = b
        .submit(
            ClientId(1),
            1,
            auth(&fx),
            dl,
            Submit::Action(ActionSubmit::BeginMacro(BeginMacroSpec::new(MacroKind::Grasp, BOOT))),
        )
        .unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent = fx.active().unwrap();
    let _ = drain_all(&mut b);

    // Start gripper child moving closed; measured jaw lags behind commanded at -0.35.
    let snap = snap_of(&fx);
    let c1 = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    };
    let slot = prepare_child_gripper_slot(
        &snap.commanded_positions,
        GripperCommand::Move,
        Some(0.2),
        false,
        0.5,
        Some(8.0),
        None,
        false,
        c1,
        armd::rt_core::requests::actions::StagedLearn::Opening,
    )
    .unwrap();
    submit_child(&mut b, ClientId(1), 2, auth(&fx), dl, BOOT, slot, false).unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    fx.step();
    let _ = drain_all(&mut b);

    // Pin measured jaw to -0.35 and make bus reject TX writes!
    let held_jaw = -0.35f32;
    drv.q.lock().unwrap()[6] = held_jaw;
    fx.core.measured_positions[6] = held_jaw;
    drv.reject_writes.store(true, Ordering::SeqCst);

    // Submit forced FinishMacro(Failed) with a diagnostic message (Minor 1).
    let fail_spec = FinishMacroSpec::failed(parent, BOOT, "TARGET_LOST", "aborted while closing");
    let r_fin = b
        .submit(
            ClientId(1),
            3,
            auth(&fx),
            fx.now() + DEFAULT_FINISH_DEADLINE,
            Submit::Action(ActionSubmit::FinishMacro(fail_spec)),
        )
        .unwrap();
    let rep1 = fx.step();
    assert!(matches!(rep1.command, Some((r, Ok(_))) if r == r_fin), "{rep1:?}");
    assert!(rep1.ended.is_none(), "terminal MUST NOT emit while bus rejects hold TX");
    assert!(
        (drv.last_written.lock().unwrap()[6] - held_jaw).abs() < 1e-4,
        "jaw target must hold measured {held_jaw}, got {}",
        drv.last_written.lock().unwrap()[6]
    );
    let reps1 = drain_all(&mut b);
    assert!(reps1.iter().any(|(_, r)| matches!(r, Reply::Ack { request, .. } if *request == r_fin)));
    assert!(!reps1.iter().any(|(_, r)| matches!(r, Reply::Terminal { .. })));

    // Several more rejected releases:
    // - Duplicate FinishMacro -> PARENT_REPLACED (no premature terminal!)
    let mut dup_auth = auth(&fx);
    dup_auth.parent_generation = parent.0;
    let r_dup = b
        .submit(
            ClientId(1),
            4,
            dup_auth,
            fx.now() + DEFAULT_FINISH_DEADLINE,
            Submit::Action(ActionSubmit::FinishMacro(fail_spec)),
        )
        .unwrap();
    let rep_dup = fx.step();
    assert_eq!(rep_dup.command, Some((r_dup, Err("PARENT_REPLACED"))));
    assert!(rep_dup.ended.is_none());
    assert!((drv.last_written.lock().unwrap()[6] - held_jaw).abs() < 1e-4);

    // - Replacement BeginMacro while finishing hold is pending bus accept -> MOTION_BUSY!
    let mut repl_auth = auth(&fx);
    repl_auth.parent_generation = 0;
    let r_repl = b
        .submit(
            ClientId(2),
            1,
            repl_auth,
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(BeginMacroSpec::new(MacroKind::Place, BOOT))),
        )
        .unwrap();
    let rep_repl = fx.step();
    assert_eq!(rep_repl.command, Some((r_repl, Err("MOTION_BUSY"))));
    assert!(rep_repl.ended.is_none());
    assert!((drv.last_written.lock().unwrap()[6] - held_jaw).abs() < 1e-4);
    let _ = drain_all(&mut b);

    // Now allow the bus to accept the hold write -> exact single Terminal arrives with message!
    drv.reject_writes.store(false, Ordering::SeqCst);
    let rep_ok = fx.step();
    assert_eq!(rep_ok.ended, Some((parent, Outcome::Failed("TARGET_LOST"))));
    assert!((drv.last_written.lock().unwrap()[6] - held_jaw).abs() < 1e-4);
    assert_eq!(
        fx.core.last_action.as_ref().and_then(|a| a.message.as_deref()),
        Some("aborted while closing"),
        "Minor 1: deferred MacroFinish must preserve finish diagnostic message"
    );
    let reps_ok = drain_all(&mut b);
    assert_eq!(
        reps_ok
            .iter()
            .filter(|(_, r)| matches!(
                r,
                Reply::Terminal { request, action, outcome: Outcome::Failed("TARGET_LOST"), children: 1 }
                    if *request == r_begin && *action == parent
            ))
            .count(),
        1
    );

    // Part B: Parent deadline expiry wins over child expiry AND defers until bus accepts jaw hold!
    let mut b2 = BeginMacroSpec::new(MacroKind::Grasp, BOOT);
    b2.macro_deadline = Some(fx.now() + Duration::from_millis(80));
    b2.timeout_code = armd::safety::BoundedText::new("GRASP_TIMEOUT");
    let r_b2 = b
        .submit(
            ClientId(1),
            10,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(b2)),
        )
        .unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent2 = fx.active().unwrap();
    let _ = drain_all(&mut b);

    let snap2 = snap_of(&fx);
    let c2 = ChildSpec {
        ticket: ChildTicket { parent: parent2, child_seq: 1 },
        timeout_s: 0.04, // shorter than parent deadline!
        timeout_code: "CHILD_TIMEOUT",
        contact: None,
    };
    let slot2 = prepare_child_gripper_slot(
        &snap2.commanded_positions,
        GripperCommand::Move,
        Some(0.8),
        false,
        0.4,
        Some(8.0),
        None,
        false,
        c2,
        armd::rt_core::requests::actions::StagedLearn::Opening,
    )
    .unwrap();
    submit_child(&mut b, ClientId(1), 11, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, BOOT, slot2, false).unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let _ = drain_all(&mut b);

    let held_jaw2 = -0.22f32;
    drv.q.lock().unwrap()[6] = held_jaw2;
    fx.core.measured_positions[6] = held_jaw2;
    drv.reject_writes.store(true, Ordering::SeqCst);

    // Jump past BOTH child deadline (40ms) and parent deadline (80ms) at once!
    clock.advance(Duration::from_millis(120));
    let rep_exp = fx.step();
    assert!(rep_exp.ended.is_none(), "parent timeout must defer terminal until bus accepts jaw hold");
    assert!((fx.core.commanded_positions[6] - held_jaw2).abs() < 1e-4);
    // One more rejected tick -> still no terminal, jaw still held!
    let rep_exp2 = fx.step();
    assert!(rep_exp2.ended.is_none());
    assert!((drv.last_written.lock().unwrap()[6] - held_jaw2).abs() < 1e-4);

    // Accept on bus -> parent emits GRASP_TIMEOUT (NOT child timeout!).
    drv.reject_writes.store(false, Ordering::SeqCst);
    let rep_exp3 = fx.step();
    assert_eq!(rep_exp3.ended, Some((parent2, Outcome::Failed("GRASP_TIMEOUT"))));
    let reps_exp = drain_all(&mut b);
    assert!(reps_exp.iter().any(|(_, r)| matches!(
        r,
        Reply::Terminal { request, action, outcome: Outcome::Failed("GRASP_TIMEOUT"), .. }
            if *request == r_b2 && *action == parent2
    )));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn review_b3_live_gripper_zero_check_refreshes_prep_env_for_subsequent_actions() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("gripper_calib.json");
    let sup = Arc::new(ArmSupervisor::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    }));
    let initial_rev;
    let zc_id = {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
        inner.measured_positions = INSPECT.to_vec();
        inner.commanded_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        inner.measured_positions[6] = -0.05;
        inner.commanded_positions[6] = -0.05;
        inner.target_positions[6] = -0.05;
        inner.gripper_calib_path = Some(path.clone());
        inner.set_mock_gripper_stall_offset(Some(0.05));
        initial_rev = inner.gripper_calib_revision;
        let epoch = inner.safety.epoch_id();
        let s2 = inner.current_admission_stamp();
        let a2 = inner.check_admission(s2).unwrap();
        SupervisorInner::start_gripper_zero_check(
            a2,
            &json!({"threshold_rad": 0.10, "store_offset": true}),
            epoch,
        )
        .unwrap()
        .0
    };

    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    sup.register_ws_connection(1).await.unwrap();

    // Wait for zero_check(store_offset=true) to complete and armd-persist to activate + refresh prep_env!
    let wait_dl = Instant::now() + Duration::from_secs(5);
    let mut refreshed = false;
    while Instant::now() < wait_dl {
        if let (Some(pub_snap), Some(env)) = (sup.hub().latest(), sup.hub().prep_env()) {
            let done = pub_snap
                .obs
                .action
                .as_ref()
                .is_some_and(|a| a.id == zc_id && a.state == "done");
            if done
                && pub_snap.rt.owner.gripper_calib_revision > initial_rev
                && env.gripper_calib_revision == pub_snap.rt.owner.gripper_calib_revision
            {
                refreshed = true;
                break;
            }
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(refreshed, "live zero_check activation must advance and republish ActionPrepEnv");

    // Immediately capture fresh snapshot -> MUST NOT return PLAN_STALE!
    let dl = Instant::now() + DEFAULT_ACTION_DEADLINE;
    let snap = ActionSnapshot::capture(&sup, sup.capture_admission_stamp(), dl)
        .await
        .expect("fresh ActionSnapshot after live calibration must succeed (not PLAN_STALE)");
    assert!(snap.env.gripper_calib_revision > initial_rev);

    // Register a per-connection reply sink for ClientId(1) so InstallPrepared commits through P-F1's router.
    let conn1_terminals = Arc::new(Mutex::new(Vec::<Reply>::new()));
    {
        let out = Arc::clone(&conn1_terminals);
        handle
            .register_connection_reply_sink(
                ClientId(1),
                Arc::new(move |_, r| {
                    out.lock().unwrap().push(r);
                    DeliveryDecision::Delivered
                }),
                None,
            )
            .unwrap();
    }

    // 1) Fresh standalone gripper succeeds!
    let g_prep = prepare_gripper(&snap, &json!({"command": "move", "fraction": 0.2, "speed": 1.0}), GripperBaselineCmd::None).unwrap();
    let g_slot = g_prep.to_plan_slot(None).unwrap();
    let write_g = |dst: &mut PlanSlot| *dst = g_slot.clone();
    let (_, mut rx_g, _guard_g) = handle
        .submit_external_action(
            ClientId(1),
            1,
            snap.owner.authority,
            dl,
            ActionSubmit::InstallPrepared {
                write: &write_g,
                kind: PreparedActionKind::Gripper,
                prepared_boot: handle.boot(),
                admission_request_id: 0,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: g_prep.stamp.gripper_calib_revision,
                power_budget_revision: None,
                camera_epoch: None,
            },
            armd::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOnly,
            false,
            None,
        )
        .unwrap();
    let mut ack_g = None;
    for _ in 0..200 {
        handle.pump_broker_replies();
        if let Ok(Ok(r)) = rx_g.try_recv() {
            ack_g = Some(r);
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(matches!(ack_g, Some(Reply::Ack { .. })), "fresh gripper after calib failed: {ack_g:?}");
    let g_action_id = match ack_g {
        Some(Reply::Ack { action: Some(a), .. }) => a,
        other => panic!("expected Ack with ActionId, got {other:?}"),
    };
    let mut g_ended = false;
    let g_wait_dl = Instant::now() + Duration::from_secs(10);
    while Instant::now() < g_wait_dl {
        handle.pump_broker_replies();
        if conn1_terminals
            .lock()
            .unwrap()
            .iter()
            .any(|r| matches!(r, Reply::Terminal { action, .. } if *action == g_action_id))
        {
            g_ended = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert!(g_ended, "fresh gripper action after calib must complete");
    tokio::time::sleep(Duration::from_millis(15)).await;

    // 2) Fresh standalone move_to succeeds!
    let snap2 = ActionSnapshot::capture(&sup, sup.capture_admission_stamp(), Instant::now() + DEFAULT_ACTION_DEADLINE)
        .await
        .unwrap();
    let p0 = armd::motion::start_pose(&snap2.plan_input_in(GoalFrame::Tcp).unwrap()).p;
    let m_prep = prepare_move_to(&snap2, &json!({"position": [p0[0] + 0.02, p0[1], p0[2]]})).unwrap();
    let m_slot = m_prep.to_plan_slot(None).unwrap();
    let write_m = |dst: &mut PlanSlot| *dst = m_slot.clone();
    let (_, mut rx_m, _guard_m) = handle
        .submit_external_action(
            ClientId(1),
            2,
            snap2.owner.authority,
            Instant::now() + DEFAULT_ACTION_DEADLINE,
            ActionSubmit::InstallPrepared {
                write: &write_m,
                kind: PreparedActionKind::MoveToLinear,
                prepared_boot: handle.boot(),
                admission_request_id: 0,
                check_workspace_revision: true,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: None,
                power_budget_revision: Some(snap2.env.power_budget_revision),
                camera_epoch: None,
            },
            armd::rt_core::reply_router::ExternalDestinationPolicy::ConnectionOnly,
            false,
            None,
        )
        .unwrap();
    let mut ack_m = None;
    for _ in 0..200 {
        handle.pump_broker_replies();
        if let Ok(Ok(r)) = rx_m.try_recv() {
            ack_m = Some(r);
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(matches!(ack_m, Some(Reply::Ack { .. })), "fresh move_to after calib failed: {ack_m:?}");
    let m_action_id = match ack_m {
        Some(Reply::Ack { action: Some(a), .. }) => a,
        other => panic!("expected Ack with ActionId, got {other:?}"),
    };
    let mut m_ended = false;
    for _ in 0..600 {
        handle.pump_broker_replies();
        if conn1_terminals
            .lock()
            .unwrap()
            .iter()
            .any(|r| matches!(r, Reply::Terminal { action, .. } if *action == m_action_id))
        {
            m_ended = true;
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert!(m_ended, "fresh move_to action after calib must complete");
    tokio::time::sleep(Duration::from_millis(15)).await;

    // 3) Fresh A7 BeginMacro -> FinishMacro succeeds once an external reply sink is attached!
    handle.attach_external_reply_sink(Arc::new(|_, _| DeliveryDecision::Delivered));
    let snap3 = ActionSnapshot::capture(&sup, sup.capture_admission_stamp(), Instant::now() + DEFAULT_ACTION_DEADLINE)
        .await
        .unwrap();
    let begin = BeginMacroSpec::new(MacroKind::Place, handle.boot());
    let (mid, _) = armd::macro_action::begin_macro_executor(
        &sup,
        &snap3.stamp,
        begin,
        Instant::now() + DEFAULT_ACTION_DEADLINE,
    )
    .await
    .expect("fresh BeginMacro after live calib must succeed");
    assert!(mid > 0);
    handle.stop_and_join();
}

#[test]
fn review_m1_m2_m3_deadline_precedence_parent_authority_and_single_use_admission() {
    let (mut fx, mut b, clock, _stop) = fixture();

    // --- Major 1: FinishMacro(Done) submitted after parent expiry with valid request deadline ---
    let mut begin = BeginMacroSpec::new(MacroKind::Place, BOOT);
    begin.macro_deadline = Some(fx.now() + Duration::from_millis(80));
    begin.timeout_code = armd::safety::BoundedText::new("PLACE_TIMEOUT");
    let r_b1 = b
        .submit(
            ClientId(1),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(begin)),
        )
        .unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent1 = fx.active().unwrap();
    let _ = drain_all(&mut b);

    // Advance virtual clock PAST parent macro_deadline while FinishMacro request deadline is still valid!
    clock.advance(Duration::from_millis(120));
    let done_spec = FinishMacroSpec::done(parent1, BOOT);
    let r_done = b
        .submit(
            ClientId(1),
            2,
            auth(&fx),
            fx.now() + DEFAULT_FINISH_DEADLINE,
            Submit::Action(ActionSubmit::FinishMacro(done_spec)),
        )
        .unwrap();
    let rep = fx.step();
    assert_eq!(rep.command, Some((r_done, Err("DEADLINE_EXPIRED"))));
    assert_eq!(rep.ended, Some((parent1, Outcome::Failed("PLACE_TIMEOUT"))));
    let reps = drain_all(&mut b);
    assert!(reps.iter().any(|(_, r)| matches!(
        r,
        Reply::Terminal { request, action, outcome: Outcome::Failed("PLACE_TIMEOUT"), .. }
            if *request == r_b1 && *action == parent1
    )));

    // --- Major 2: Two-client parent authority with leases disabled ---
    assert!(!fx.core.lease_enabled);
    fx.core.register_live_connection(11).unwrap();
    fx.core.register_live_connection(22).unwrap();
    let r_b2 = b
        .submit(
            ClientId(11),
            1,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::BeginMacro(BeginMacroSpec::new(MacroKind::Sequence, BOOT))),
        )
        .unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent2 = fx.active().unwrap();
    let _ = drain_all(&mut b);

    // Client 22 (different client!) tries InstallChild with parent2's ID -> MUST refuse LEASE_LOST!
    let snap = snap_of(&fx);
    let mut tgt = snap.commanded_positions.clone();
    tgt[0] += 0.03;
    let max_vel: Vec<f32> = snap.env.planning_limits(None).iter().map(|l| l.max_velocity).collect();
    let c1 = ChildSpec {
        ticket: ChildTicket { parent: parent2, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "SEQUENCE_TIMEOUT",
        contact: None,
    };
    let slot = workspace_rt_support::certified_joint_child(&snap, &tgt, &max_vel, 0.2, None, c1);
    let r_hijack_child = submit_child(&mut b, ClientId(22), 1, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, BOOT, slot, true).unwrap();
    assert_eq!(fx.step().command, Some((r_hijack_child, Err("LEASE_LOST"))));
    assert_eq!(fx.active(), Some(parent2));

    // Client 22 tries FinishMacro(Done) with parent2's ID -> MUST refuse LEASE_LOST!
    let r_hijack_fin = b
        .submit(
            ClientId(22),
            2,
            auth(&fx),
            fx.now() + DEFAULT_FINISH_DEADLINE,
            Submit::Action(ActionSubmit::FinishMacro(FinishMacroSpec::done(parent2, BOOT))),
        )
        .unwrap();
    assert_eq!(fx.step().command, Some((r_hijack_fin, Err("LEASE_LOST"))));
    assert_eq!(fx.active(), Some(parent2));
    let _ = drain_all(&mut b);

    // Original owner Client 11 finishes parent2 cleanly!
    b.submit(
        ClientId(11),
        2,
        auth(&fx),
        fx.now() + DEFAULT_FINISH_DEADLINE,
        Submit::Action(ActionSubmit::FinishMacro(FinishMacroSpec::done(parent2, BOOT))),
    )
    .unwrap();
    assert_eq!(fx.step().ended, Some((parent2, Outcome::Completed)));
    let _ = r_b2;
    let _ = drain_all(&mut b);

    // --- Major 3: Single-use original admission_request_id across InstallPrepared & BeginMacro ---
    let snap = snap_of(&fx);
    let prep = prepare_gripper(&snap, &json!({"command": "open", "speed": 1.0}), GripperBaselineCmd::None).unwrap();
    let slot1 = prep.to_plan_slot(None).unwrap();
    let slot2 = prep.to_plan_slot(None).unwrap();
    let orig_req_id = 4242u64;
    let w1 = |dst: &mut PlanSlot| *dst = slot1.clone();
    let r_first = b
        .submit(
            ClientId(1),
            10,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::InstallPrepared {
                write: &w1,
                kind: PreparedActionKind::Gripper,
                prepared_boot: BOOT,
                admission_request_id: orig_req_id,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: prep.stamp.gripper_calib_revision,
                power_budget_revision: None,
                camera_epoch: None,
            }),
        )
        .unwrap();
    assert!(matches!(fx.step().command, Some((r, Ok(_))) if r == r_first));
    let _ = step_until_ended(&mut fx, 400);
    let _ = drain_all(&mut b);

    // Re-submit the SAME original admission_request_id with a brand new broker seq/RequestId -> STALE_ADMISSION!
    let w2 = |dst: &mut PlanSlot| *dst = slot2.clone();
    let r_second = b
        .submit(
            ClientId(1),
            11,
            auth(&fx),
            fx.now() + DEFAULT_ACTION_DEADLINE,
            Submit::Action(ActionSubmit::InstallPrepared {
                write: &w2,
                kind: PreparedActionKind::Gripper,
                prepared_boot: BOOT,
                admission_request_id: orig_req_id,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: prep.stamp.gripper_calib_revision,
                power_budget_revision: None,
                camera_epoch: None,
            }),
        )
        .unwrap();
    assert_eq!(fx.step().command, Some((r_second, Err("STAMP_REUSED"))));

    // Same for BeginMacro with reused admission_request_id = 4343!
    let mut bm = BeginMacroSpec::new(MacroKind::Place, BOOT);
    bm.admission_request_id = 4343;
    let r_bm1 = b
        .submit(ClientId(1), 12, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, Submit::Action(ActionSubmit::BeginMacro(bm)))
        .unwrap();
    assert!(matches!(fx.step().command, Some((r, Ok(_))) if r == r_bm1));
    let p_bm = fx.active().unwrap();
    b.submit(ClientId(1), 13, auth(&fx), fx.now() + DEFAULT_FINISH_DEADLINE, Submit::Action(ActionSubmit::FinishMacro(FinishMacroSpec::done(p_bm, BOOT)))).unwrap();
    assert_eq!(fx.step().ended, Some((p_bm, Outcome::Completed)));
    let _ = drain_all(&mut b);

    let r_bm2 = b
        .submit(ClientId(1), 14, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, Submit::Action(ActionSubmit::BeginMacro(bm)))
        .unwrap();
    assert_eq!(fx.step().command, Some((r_bm2, Err("STAMP_REUSED"))));
}

#[test]
fn review_m4_m5_gripper_calib_and_power_budget_revision_fencing() {
    let (mut fx, mut b, _clock, _stop) = fixture();
    let dl = fx.now() + DEFAULT_ACTION_DEADLINE;

    // --- Major 4: gripper_calib_revision change between prepare and commit -> PLAN_STALE ---
    let snap = snap_of(&fx);
    let g_prep = prepare_gripper(&snap, &json!({"command": "open", "speed": 1.0}), GripperBaselineCmd::None).unwrap();
    assert_eq!(g_prep.stamp.gripper_calib_revision, Some(fx.core.gripper_calib_revision));
    let g_slot = g_prep.to_plan_slot(None).unwrap();
    // Bump gripper_calib_revision before commit!
    fx.core.gripper_calib_revision += 1;
    let wg = |dst: &mut PlanSlot| *dst = g_slot.clone();
    let r_g = b
        .submit(
            ClientId(1),
            1,
            auth(&fx),
            dl,
            Submit::Action(ActionSubmit::InstallPrepared {
                write: &wg,
                kind: PreparedActionKind::Gripper,
                prepared_boot: BOOT,
                admission_request_id: 0,
                check_workspace_revision: false,
                poses_revision: None,
                calibration_revision: None,
                gripper_calib_revision: g_prep.stamp.gripper_calib_revision,
                power_budget_revision: None,
                camera_epoch: None,
            }),
        )
        .unwrap();
    assert_eq!(fx.step().command, Some((r_g, Err("PLAN_STALE"))));
    let _ = drain_all(&mut b);

    // Same for child gripper and child Cartesian power_budget_revision (Major 5)!
    b.submit(ClientId(1), 2, auth(&fx), dl, Submit::Action(ActionSubmit::BeginMacro(BeginMacroSpec::new(MacroKind::Place, BOOT)))).unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent = fx.active().unwrap();
    let _ = drain_all(&mut b);

    let snap2 = snap_of(&fx);
    let old_g_rev = snap2.env.gripper_calib_revision;
    let old_p_rev = snap2.env.power_budget_revision;

    // Stale child gripper_calib_revision -> PLAN_STALE!
    fx.core.gripper_calib_revision += 1;
    let cg = ChildSpec { ticket: ChildTicket { parent, child_seq: 1 }, timeout_s: 10.0, timeout_code: "PLACE_TIMEOUT", contact: None };
    let cg_slot = prepare_child_gripper_slot(&snap2.commanded_positions, GripperCommand::Open, None, false, 1.0, Some(8.0), None, false, cg, armd::rt_core::requests::actions::StagedLearn::Opening).unwrap();
    let wcg = |dst: &mut PlanSlot| *dst = cg_slot.clone();
    let r_cg = b
        .submit(
            ClientId(1),
            3,
            auth(&fx),
            dl,
            Submit::Action(ActionSubmit::InstallChild {
                write: &wcg,
                prepared_boot: BOOT,
                check_workspace_revision: false,
                calibration_revision: None,
                grasp_setup_revision: None,
                gripper_calib_revision: Some(old_g_rev),
                power_budget_revision: None,
            }),
        )
        .unwrap();
    assert_eq!(fx.step().command, Some((r_cg, Err("PLAN_STALE"))));

    // Stale child power_budget_revision -> PLAN_STALE (Major 5)!
    fx.core.power_budget_revision += 1;
    let input = snap2.plan_input_in(GoalFrame::Tcp).unwrap();
    let p0 = armd::motion::start_pose(&input).p;
    let path = armd::motion::plan_cartesian(&input, armd::motion::resolve_goal(&input, &GoalSpec::Absolute { p: [p0[0] + 0.015, p0[1], p0[2]], r: None }), Speed::default()).unwrap();
    let cc = ChildSpec { ticket: ChildTicket { parent, child_seq: 1 }, timeout_s: 10.0, timeout_code: "PLACE_TIMEOUT", contact: None };
    let cc_slot = armd::rt_core::requests::actions::prepare_child_cartesian_slot(&snap2.commanded_positions, &path, None, cc).unwrap();
    let wcc = |dst: &mut PlanSlot| *dst = cc_slot.clone();
    let r_cc = b
        .submit(
            ClientId(1),
            4,
            auth(&fx),
            dl,
            Submit::Action(ActionSubmit::InstallChild {
                write: &wcc,
                prepared_boot: BOOT,
                check_workspace_revision: true,
                calibration_revision: None,
                grasp_setup_revision: None,
                gripper_calib_revision: None,
                power_budget_revision: Some(old_p_rev),
            }),
        )
        .unwrap();
    assert_eq!(fx.step().command, Some((r_cc, Err("PLAN_STALE"))));
}

#[test]
fn review_m8_m9_mixed_legacy_child_refused_and_gripper_to_jog_replacement_order() {
    use armd::rt_core::ops::Primitive;
    use armd::safety::SafetyState;

    let clock = VirtualClock::starting_at(Instant::now());
    let drv = RejectingBusDriver::new(&INSPECT, clock.clone());
    let mut inner = SupervisorInner::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    });
    inner.lease_enabled = false;
    inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv.clone())));
    inner.register_live_connection(1).unwrap();
    inner.commanded_positions = INSPECT.to_vec();
    inner.measured_positions = INSPECT.to_vec();
    inner.target_positions = INSPECT.to_vec();
    {
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
    }
    for _ in 0..3 {
        inner.tick(DT);
    }
    let (mut fx, mut b, _clock, _stop) = ReleaseFixture::new_with_clock(
        inner,
        BOOT,
        Capacities {
            commands: 8,
            plans: 4,
            replies: 32,
        },
        clock,
    );
    let dl = fx.now() + DEFAULT_ACTION_DEADLINE;

    // --- Major 8: Legacy Submit::Install child against A7 ActiveSlot::Macro -> UNSUPPORTED ---
    let r_begin = b
        .submit(ClientId(1), 1, auth(&fx), dl, Submit::Action(ActionSubmit::BeginMacro(BeginMacroSpec::new(MacroKind::Sequence, BOOT))))
        .unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    let parent = fx.active().unwrap();
    let _ = drain_all(&mut b);

    let mut q_arr = [0.0f32; MAX_DOF];
    q_arr[..INSPECT.len()].copy_from_slice(&INSPECT);
    let mut tgt_arr = q_arr;
    tgt_arr[0] += 0.03;
    let legacy_child_prim = Primitive::JointQuinticLimited {
        dof: INSPECT.len() as u8,
        start: q_arr,
        q: tgt_arr,
        max_velocity: [1.0; MAX_DOF],
        duration_s: 0.2,
        settle_s: 0.1,
        child: Some(ChildSpec {
            ticket: ChildTicket { parent, child_seq: 1 },
            timeout_s: 10.0,
            timeout_code: "SEQUENCE_TIMEOUT",
            contact: None,
        }),
    };
    let w_leg = |dst: &mut PlanSlot| dst.set(legacy_child_prim);
    let r_leg = b
        .submit(ClientId(1), 2, auth(&fx), dl, Submit::Install(&w_leg))
        .unwrap();
    assert_eq!(fx.step().command, Some((r_leg, Err("UNSUPPORTED"))));
    assert_eq!(fx.active(), Some(parent), "refused mixed legacy child must keep A7 parent intact");
    let reps_m8 = drain_all(&mut b);
    assert!(!reps_m8.iter().any(|(_, r)| matches!(r, Reply::Terminal { .. })));

    // --- Major 9: Active macro gripper child replaced by RT jog -> post-quiesce start, target, SafetyState::Moving, Terminal(old) < Ack(new) ---
    let snap = snap_of(&fx);
    let cg = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "SEQUENCE_TIMEOUT",
        contact: None,
    };
    let cg_slot = prepare_child_gripper_slot(&snap.commanded_positions, GripperCommand::Move, Some(0.1), false, 0.5, Some(8.0), None, false, cg, armd::rt_core::requests::actions::StagedLearn::Opening).unwrap();
    submit_child(&mut b, ClientId(1), 3, auth(&fx), dl, BOOT, cg_slot, false).unwrap();
    assert!(fx.step().command.unwrap().1.is_ok());
    fx.step();
    let _ = drain_all(&mut b);

    // Diverge measured jaw (-0.25) from commanded jaw (-0.55) to verify post-quiesce start!
    let meas_jaw = -0.25f32;
    drv.q.lock().unwrap()[6] = meas_jaw;
    fx.core.measured_positions[6] = meas_jaw;
    fx.core.commanded_positions[6] = -0.55;

    let mut jog_start = [0.0f32; MAX_DOF];
    jog_start[..INSPECT.len()].copy_from_slice(&fx.core.commanded_positions);
    jog_start[6] = meas_jaw; // post-quiesce jaw position!
    let mut jog_target = jog_start;
    jog_target[0] += 0.12;
    let mut jog_auth = auth(&fx);
    jog_auth.parent_generation = 0;
    let mut jog_snap = armd::rt_core::requests::motion::MotionPlanSnapshot::from_supervisor(&fx.core);
    jog_snap.commanded_positions = jog_start[..INSPECT.len()].to_vec();
    jog_snap.commanded_velocities[6] = 0.0;
    jog_snap.authority = armd::rt_core::requests::motion::PlanAuthority {
        boot: BOOT,
        epoch: jog_auth.epoch,
        lease_generation: jog_auth.lease_generation,
        stop_generation: jog_auth.stop_generation,
        deadline: dl,
    };
    let jog_plan = armd::rt_core::requests::motion::prepare_motion(
        &jog_snap,
        &armd::rt_core::requests::motion::MotionRequest::jog(
            jog_target[..INSPECT.len()].to_vec(),
            Some(0.4),
            None,
        ),
    )
    .unwrap();
    let w_jog = |dst: &mut PlanSlot| armd::rt_core::requests::motion::stage_jog(dst, &jog_plan.slot);
    let r_jog = b
        .submit(ClientId(1), 4, jog_auth, dl, Submit::Install(&w_jog))
        .unwrap();
    let rep_jog = fx.step();
    assert!(matches!(rep_jog.command, Some((r, Ok(_))) if r == r_jog), "{rep_jog:?}");
    let jog_id = fx.active().expect("jog must be active");
    assert_ne!(jog_id, parent);
    // Verify target_positions is the JOG's target (NOT overwritten by old quiesce!),
    // jaw snapped to meas_jaw, and safety is SafetyState::Moving (NOT reset to Armed!).
    assert!(
        (fx.core.target_positions[0] - jog_target[0]).abs() < 1e-4,
        "jog target J1 was overwritten: expected {}, got {}",
        jog_target[0],
        fx.core.target_positions[0]
    );
    assert!(
        (fx.core.target_positions[6] - meas_jaw).abs() < 1e-4,
        "jog target J7 must preserve post-quiesce jaw {meas_jaw}, got {}",
        fx.core.target_positions[6]
    );
    assert_eq!(fx.core.safety.state(), &SafetyState::Moving, "safety state must remain Moving after replacement");
    let reps_jog = drain_all(&mut b);
    let pos_term = reps_jog
        .iter()
        .position(|(_, r)| matches!(r, Reply::Terminal { request, action, outcome: Outcome::Superseded, .. } if *request == r_begin && *action == parent))
        .expect("old parent must emit exactly one Terminal(Superseded)");
    let pos_ack = reps_jog
        .iter()
        .position(|(_, r)| matches!(r, Reply::Ack { request, action: Some(a), .. } if *request == r_jog && *a == jog_id))
        .expect("new jog must emit Ack");
    assert!(pos_term < pos_ack, "Terminal(old) must strictly precede Ack(new): {reps_jog:?}");
    // Verify old parent emitted EXACTLY ONE terminal!
    assert_eq!(
        reps_jog
            .iter()
            .filter(|(_, r)| matches!(r, Reply::Terminal { action, .. } if *action == parent))
            .count(),
        1
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn review_m10_reply_router_interleaved_external_and_backpressure() {
    let sup = Arc::new(ArmSupervisor::new(ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    }));
    sup.set_lease_enabled(false).await;
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
        let s = inner.current_admission_stamp();
        let a = inner.check_admission(s).unwrap();
        SupervisorInner::enable_torque(a).unwrap();
        for _ in 0..3 {
            inner.tick(DT);
        }
    }
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
        .await
        .unwrap();
    sup.register_ws_connection(99).await.unwrap();
    sup.register_ws_connection(7).await.unwrap();
    for _ in 0..100 {
        if sup.hub().latest().is_some_and(|s| !s.rt.owner.boot.is_zero()) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    // Submit 3 external refused commands whose replies sit at the head of the broker reply ring!
    let pub_snap = sup.hub().latest().unwrap();
    let dl = Instant::now() + DEFAULT_ACTION_DEADLINE;
    let mut ext_reqs = Vec::new();
    for seq in 1..=3u64 {
        let mut bad_begin = BeginMacroSpec::new(MacroKind::Place, BootId(9999));
        bad_begin.admission_request_id = 0;
        let r = handle
            .broker()
            .lock()
            .unwrap()
            .submit(
                ClientId(99),
                seq,
                pub_snap.rt.owner.authority,
                dl,
                Submit::Action(ActionSubmit::BeginMacro(bad_begin)),
            )
            .unwrap();
        ext_reqs.push(r);
    }
    // Wait until all 3 external replies are in the broker ring / external queue, then attach
    // a backpressurable ExternalReplySink so they remain buffered while BeginMacro/MacroCtx run!
    tokio::time::sleep(Duration::from_millis(40)).await;
    let bp_gate = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let drained_sink = Arc::new(Mutex::new(Vec::<(ClientId, Reply)>::new()));
    {
        let gate = Arc::clone(&bp_gate);
        let out = Arc::clone(&drained_sink);
        handle.attach_external_reply_sink(Arc::new(move |c, r| {
            if gate.load(std::sync::atomic::Ordering::Acquire) {
                DeliveryDecision::Backpressured
            } else {
                out.lock().unwrap().push((c, r));
                DeliveryDecision::Delivered
            }
        }));
    }
    assert_eq!(handle.pending_external_replies(), 3, "external replies must buffer in FIFO without dropping");

    // While external consumer is backpressured, drive BeginMacro + MacroCtx::install_joint_child + finish!
    let mut adm = sup.capture_admission_stamp();
    adm.connection_id = 7;
    let snap = ActionSnapshot::capture(&sup, adm, dl).await.unwrap();
    let mut begin = BeginMacroSpec::new(MacroKind::Sequence, handle.boot());
    begin.admission_request_id = adm.request_id;
    let (parent_id, r_begin) = armd::macro_action::begin_macro_executor(&sup, &snap.stamp, begin, dl)
        .await
        .expect("BeginMacro must NOT deadlock behind backpressured external replies");
    let ctx = MacroCtx {
        sup: sup.clone(),
        id: parent_id,
        stamp: adm,
        deadline: Instant::now() + Duration::from_secs(10),
        phase_timeout_s: 8.0,
        timeout_code: "SEQUENCE_TIMEOUT",
        timeout_message: "timeout".into(),
    };
    let mut tgt = snap.commanded_positions.clone();
    tgt[0] += 0.04;
    ctx.install_joint_child("s1", tgt, snap.env.planning_limits(Some(0.8)), true, None, None)
        .await
        .expect("MacroCtx child must succeed despite backpressured external replies");
    ctx.finish(FinishState::Done, None, None, None, None, HeldUpdate::Unchanged).await;
    tokio::time::sleep(Duration::from_millis(40)).await;

    // Now release sink backpressure and pump -> assert EXACT FIFO order into the attached sink:
    // ext_reqs[0..3] Refused followed by BeginMacro Terminal(Completed), and ZERO internal child/finish ACKs!
    bp_gate.store(false, std::sync::atomic::Ordering::Release);
    handle.pump_broker_replies();
    let drained = drained_sink.lock().unwrap().clone();
    assert_eq!(drained.len(), 4, "expected 3 external Refused + 1 BeginMacro Terminal, got {drained:?}");
    for (idx, req_id) in ext_reqs.iter().enumerate() {
        assert!(
            matches!(drained[idx], (ClientId(99), Reply::Refused { request, code: "WRONG_TARGET", .. }) if request == *req_id),
            "FIFO mismatch at index {idx}: {:?}",
            drained[idx]
        );
    }
    assert!(
        matches!(
            drained[3],
            (ClientId(7), Reply::Terminal { request, action, outcome: Outcome::Completed, children: 1 })
                if request == r_begin && action == ActionId(parent_id)
        ),
        "expected BeginMacro Terminal(Completed, children=1) at tail, got {:?}",
        drained[3]
    );
    handle.stop_and_join();
}

struct DetachedMockVision {
    next_id: std::sync::atomic::AtomicU64,
}

impl DetachedMockVision {
    fn new() -> Self {
        Self {
            next_id: std::sync::atomic::AtomicU64::new(1),
        }
    }
}

impl armd::grasp::DetectionSource for DetachedMockVision {
    fn inference_enabled(&self) -> armd::grasp::BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _enabled: bool) -> armd::grasp::BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> armd::grasp::BoxFuture<'_, Result<Option<armd::grasp::DetectionFrame>, String>> {
        self.trigger_with_focus(&["yolo"], 100, None)
    }
    fn per_request_pipelines(&self) -> armd::grasp::BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn trigger_with_focus(
        &self,
        _pipelines: &'static [&'static str],
        _wait_ms: u64,
        _focus: Option<&armd::grasp::MaskFocus>,
    ) -> armd::grasp::BoxFuture<'_, Result<Option<armd::grasp::DetectionFrame>, String>> {
        let id = self.next_id.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        Box::pin(async move {
            Ok(Some(armd::grasp::DetectionFrame {
                frame_id: id,
                captured_at: Instant::now(),
                policy_captured_at: None,
                image_size_px: [640.0, 480.0],
                depth: None,
                model_generation: Some(1),
                instance_id: None,
                detections: vec![armd::grasp::Detection {
                    label: "cube".into(),
                    score: 0.95,
                    raw_score_valid: true,
                    box_norm: [0.46, 0.46, 0.54, 0.54],
                    angle_deg: Some(15.0),
                    angle_conf: Some(0.9),
                    grasp_width_px: Some(36.0),
                    mask_focus: false,
                    disp_fg: None,
                    disp_bg: None,
                    depth_conf: None,
                    length_px: None,
                    jaw_clear: None,
                    depth_angle_deg: None,
                    depth_angle_conf: None,
                    depth_width_px: None,
                    contour_norm: None,
                }],
            }))
        })
    }
}
