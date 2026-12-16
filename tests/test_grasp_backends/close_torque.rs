use super::*;

async fn assert_refused(sc: &Scene, body: &Value, code: &str) {
    let source = RecordingSource::unreachable();
    let dry = grasp::dry_run_task(&sc.sup, &source, body).await.fields();
    assert_eq!(dry["reachable"], false, "{dry:?}");
    assert_eq!(dry["code"], code, "{dry:?}");
    assert!(dry["message"].as_str().unwrap().contains("close_torque_nm"), "{dry:?}");
    let live = sc.prepare_live(body).await.err().expect("refuse before planning");
    let api = armd::api::rest::ApiError::from(live);
    assert_eq!(api.code.as_deref().unwrap_or(&api.error), code);
    assert!(api.message.contains("close_torque_nm"), "{}", api.message);
    assert_eq!(source.mode_calls.load(Ordering::SeqCst), 0);
    assert!(sc.sup.hub().latest().is_none_or(|s| s.obs.action.is_none()));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn close_torque_is_per_grasp_and_validated_before_planning() {
    for owner in Owner::BOTH {
        let sc = Scene::start_dm(owner, json!({}), vec![], [0.30, 0.0, 0.26]).await;
        let poly = banana([0.30, 0.0], 0.12, 30.0, 0.034, 90.0);
        let mut body = sc.request(&poly, 0.035);
        for strategy in ["legacy", "adaptive"] {
            body["strategy"] = json!(strategy);
            for invalid in [json!(false), json!("0.2"), json!(-0.2), json!(0), json!(1e100),
                            json!(1e-100), json!(0.01), json!(1.01)] {
                body["close_torque_nm"] = invalid;
                assert_refused(&sc, &body, "INVALID_COMMAND").await;
            }
            for limit in [0.0667_f32, 0.2, 1.0] {
                body["close_torque_nm"] = json!(limit);
                let pending = sc.prepare_live(&body).await.unwrap();
                assert_eq!(pending.request.close_torque_nm, Some(limit));
            }
            body["close_torque_nm"] = Value::Null;
            assert_eq!(sc.prepare_live(&body).await.unwrap().request.close_torque_nm, None);
            body.as_object_mut().unwrap().remove("close_torque_nm");
            assert_eq!(sc.prepare_live(&body).await.unwrap().request.close_torque_nm, None);
        }
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn suction_refuses_close_torque_before_tool_io() {
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    )).unwrap();
    pack.tcp_offset = Some([0.105, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    let setup = GraspSetup::default();
    cfg.grasp = Some(setup.clone());
    for owner in Owner::BOTH {
        let sc = Scene::start(owner, cfg.clone(), setup.clone(), vec![0.0; cfg.dof]).await;
        let body = json!({"label":"sheet","box_norm":[0.4,0.4,0.6,0.6],"close_torque_nm":0.2});
        assert_refused(&sc, &body, "UNSUPPORTED").await;
        sc.stop();
    }
}

struct PreopenTorqueRig {
    q: [f32; 7],
    v: [f32; 7],
    tau: [f32; 7],
    enabled: armd::driver::EnableState,
    reached_open: bool,
    obstacle_j7: f32,
    obstacle_hit: bool,
    open_peak_abs_tau: f32,
    preopen_max_j7: f32,
}

struct PreopenTorqueDriver(Arc<Mutex<PreopenTorqueRig>>);

impl armd::driver::ArmDriver for PreopenTorqueDriver {
    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> armd::driver::EnableState { self.0.lock().unwrap().enabled }
    fn is_feedback_valid(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { vec![Some(Duration::ZERO); 7] }
    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> {
        let r = self.0.lock().unwrap();
        Ok((0..7)
            .map(|i| armd::model::JointState {
                position: r.q[i],
                velocity: r.v[i],
                torque: r.tau[i],
                temperature: 30.0,
            })
            .collect())
    }
    fn write_joint_targets(&mut self, targets: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> {
        let mut r = self.0.lock().unwrap();
        for (i, t) in targets.iter().enumerate().take(6) {
            r.v[i] = (t.position - r.q[i]) / 0.02;
            r.q[i] = t.position;
            r.tau[i] = 0.0;
        }
        if let Some(t) = targets.get(6) {
            let prev = r.q[6];
            let mut next = t.position;
            let vel = (next - prev) / 0.02;
            if prev <= -5.4 {
                r.reached_open = true;
            }
            let tau = if vel < -0.02 {
                // Full-open step: 0.40 N·m pushing open (> 0.2 N·m grasp cap, < 1.0 N·m profile cap).
                r.open_peak_abs_tau = r.open_peak_abs_tau.max(0.40);
                -0.40
            } else if r.reached_open && next >= r.obstacle_j7 {
                // Pre-open closing obstacle: 0.25 N·m (> 0.2 N·m grasp cap, < 0.444 N·m stall, < 1.0 N·m profile cap).
                next = r.obstacle_j7;
                r.obstacle_hit = true;
                0.25
            } else if r.reached_open && vel > 0.02 {
                // Free closing below the 0.2 N·m grasp cap must not trip prematurely.
                0.15
            } else {
                0.0
            };
            r.v[6] = (next - prev) / 0.02;
            r.q[6] = next;
            r.tau[6] = tau;
            if r.reached_open {
                r.preopen_max_j7 = r.preopen_max_j7.max(next);
            }
        }
        Ok(())
    }
    fn set_torque(&mut self, on: bool) -> Result<(), armd::driver::ArmDriverError> {
        self.0.lock().unwrap().enabled = if on {
            armd::driver::EnableState::Enabled
        } else {
            armd::driver::EnableState::Disabled
        };
        Ok(())
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    armd::memory_rt_ext!(accessors);
}

armd::memory_rt_ext!(PreopenTorqueDriver);

struct CenteredSimSource {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    object: Vec3,
    frame: AtomicUsize,
}

impl CenteredSimSource {
    fn project_box(&self, pose: &Pose) -> [f64; 4] {
        let half = 0.015;
        let mut b = [1.0f64, 1.0, 0.0, 0.0];
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for z in [self.object[2], self.object[2] + 0.03] {
                    let pt = [self.object[0] + sx * half, self.object[1] + sy * half, z];
                    if let Some(px) = self.cam.project(pose, &pt) {
                        let uv = self.cam.to_norm(px);
                        b = [b[0].min(uv[0]), b[1].min(uv[1]), b[2].max(uv[0]), b[3].max(uv[1])];
                    }
                }
            }
        }
        b
    }
}

impl DetectionSource for CenteredSimSource {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(true) }) }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
    fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(5)).await;
            let q = self.sup.get_observation().await.positions;
            let pose = ArmConfig::rebot_dm().arm_model.fk(&kinematics::q6(&q));
            let b = self.project_box(&pose);
            let id = self.frame.fetch_add(1, Ordering::SeqCst) as u64 + 1;
            let now = Instant::now();
            Ok(Some(grasp::DetectionFrame {
                frame_id: id,
                captured_at: now,
                policy_captured_at: Some(now),
                image_size_px: self.cam.size,
                detections: vec![grasp::Detection {
                    label: "cup".into(),
                    score: 0.95,
                    raw_score_valid: true,
                    box_norm: b,
                    angle_deg: Some(0.0),
                    angle_conf: Some(0.1),
                    grasp_width_px: Some(110.0),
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
                depth: None,
                model_generation: None,
                instance_id: None,
            }))
        })
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn preopen_move_carries_close_torque_cap_and_full_open_keeps_profile_cap_both_owners() {
    use armd::motion::{GripperCommand, Reference};
    use armd::model::MotionLimitReason;
    use armd::rt_core::broker::{ClientId, DeliveryDecision, Reply};

    for owner in Owner::BOTH {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.collision = None;
        cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(armd::model::JawOpening {
            calibrated: true,
            ..armd::model::JawOpening::sim_default()
        });
        let setup = GraspSetup {
            pre_open: grasp::PreOpen::On,
            pre_open_margin_m: 0.015,
            approach_speed_mps: 0.15,
            descend_speed_mps: 0.15,
            settle_delay_s: 0.02,
            height_probe_m: 0.0,
            recentre_height_m: 0.0,
            post_lift_settle_ms: 50,
            stable_frames: 2,
            median_frames: 2,
            ..GraspSetup::default()
        };
        let cam = CamModel::resolved(
            &cfg.arm_model,
            &setup,
            &cfg.camera_mount,
            &armd::camera_orientation::CamView::sensor(),
        );
        // Solve a look-down pose over [0.30, 0.0, table_z + approach_height_m] with J7 closed (0.0)
        // so the initial full-open step exercises the entire opening stroke under 0.40 N·m torque.
        let r_down = grasp::look_down(&cfg.arm_model.fk(&INSPECT).r);
        let obj = [0.30, 0.0, setup.table_z_m];
        let goal = Pose::new(r_down, [obj[0], obj[1], setup.table_z_m + setup.approach_height_m]);
        let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
        let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
        let mut q6 = INSPECT;
        for _ in 0..200 {
            let sol = cfg.arm_model.solve_dls(&goal, &q6, &lo, &hi, kinematics::PAR.w);
            q6 = sol.q;
            if sol.ok { break; }
        }
        let start_pose = cfg.arm_model.fk(&q6);
        let mut q7 = [0.0f32; 7];
        for i in 0..6 { q7[i] = q6[i] as f32; }
        q7[6] = 0.0;

        let rig = Arc::new(Mutex::new(PreopenTorqueRig {
            q: q7,
            v: [0.0; 7],
            tau: [0.0; 7],
            enabled: armd::driver::EnableState::Disabled,
            reached_open: false,
            obstacle_j7: -4.2,
            obstacle_hit: false,
            open_peak_abs_tau: 0.0,
            preopen_max_j7: f32::NEG_INFINITY,
        }));
        let sup = Arc::new(ArmSupervisor::new(cfg).with_driver(Box::new(PreopenTorqueDriver(rig.clone()))));
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            inner.commanded_positions = q7.to_vec();
            inner.measured_positions = q7.to_vec();
            inner.target_positions = q7.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
            inner.tick(0.02);
            inner.set_grasp_setup(setup.clone());
        }

        let sink_replies = Arc::new(Mutex::new(Vec::<(ClientId, Reply)>::new()));
        let handle = match owner {
            Owner::Legacy => None,
            Owner::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                sup.register_ws_connection(77).await.unwrap();
                let hub = sup.hub();
                tokio::time::timeout(Duration::from_secs(2), async {
                    while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .unwrap();
                let sink_out = Arc::clone(&sink_replies);
                h.attach_external_reply_sink(Arc::new(move |c, r| {
                    sink_out.lock().unwrap().push((c, r));
                    DeliveryDecision::Delivered
                }));
                Some(h)
            }
        };

        let source = Arc::new(CenteredSimSource {
            sup: sup.clone(),
            cam: cam.clone(),
            object: obj,
            frame: AtomicUsize::new(0),
        });
        let box_norm = source.project_box(&start_pose);
        let body = json!({
            "label": "cup",
            "box_norm": box_norm,
            "close_torque_nm": 0.2,
            "approach": "direct",
            "overrides": { "pre_open": "on" }
        });

        let mut adm = sup.capture_admission_stamp();
        if owner == Owner::Executor {
            adm.connection_id = 77;
        }
        let action_id = match owner {
            Owner::Legacy => grasp::start(&sup, adm, source.clone(), &body).await.unwrap().0,
            Owner::Executor => {
                let snap = ActionSnapshot::capture(&sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE)
                    .await
                    .unwrap();
                let pending = grasp::prepare_from_snapshot(&snap, &body, snap.owner.authority.epoch).unwrap();
                let planned = grasp::plan(pending).unwrap();
                grasp::begin_executor(&sup, adm, source.clone(), planned).await.unwrap().0
            }
        };

        let mut saw_preopen_policy: Option<(GripperCommand, bool, Option<f32>)> = None;
        let mut saw_open_zero_trips = false;
        let mut saw_preopen_force_trip = false;
        let deadline = Instant::now() + Duration::from_secs(20);
        let terminal_action = loop {
            assert!(Instant::now() < deadline, "{owner:?}: grasp timed out before completing");
            match owner {
                Owner::Legacy => {
                    {
                        let mut inner = sup.inner().write().await;
                        inner.tick(0.02);
                        let phase = inner.last_action.as_ref().and_then(|a| a.phase.as_deref());
                        if phase == Some("open") && rig.lock().unwrap().open_peak_abs_tau >= 0.40 {
                            assert_eq!(inner.gripper_force_trips, 0, "full-open must not trip on 0.40 N·m");
                            saw_open_zero_trips = true;
                        }
                        if phase == Some("preopen") {
                            if let Some(Reference::Gripper(gm)) =
                                inner.active_trajectory.as_ref().map(|t| &t.reference)
                            {
                                saw_preopen_policy = Some((
                                    gm.request.command,
                                    gm.request.grasp,
                                    gm.policy.max_close_torque_nm,
                                ));
                            }
                            if inner.gripper_force_trips >= 1 && inner.gripper_force_capped {
                                saw_preopen_force_trip = true;
                            }
                        }
                        if let Some(a) = inner.last_action.clone().filter(|a| a.id == action_id && !a.is_running()) {
                            break a;
                        }
                    }
                    tokio::time::sleep(Duration::from_millis(2)).await;
                }
                Owner::Executor => {
                    handle.as_ref().unwrap().pump_broker_replies();
                    let obs = sup.get_observation().await;
                    let phase = obs.action.as_ref().and_then(|a| a.phase.as_deref());
                    let g = obs.gripper.as_ref();
                    if phase == Some("open") && rig.lock().unwrap().open_peak_abs_tau >= 0.40 {
                        assert_eq!(
                            g.map_or(0, |x| x.force_limit_trips),
                            0,
                            "executor full-open must not trip on 0.40 N·m"
                        );
                        saw_open_zero_trips = true;
                    }
                    if phase == Some("preopen")
                        && g.is_some_and(|x| x.force_limit_trips >= 1 && x.force_limited)
                    {
                        saw_preopen_force_trip = true;
                    }
                    if let Some(a) = obs.action.filter(|a| a.id == action_id && !a.is_running()) {
                        break a;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            }
        };

        {
            let r = rig.lock().unwrap();
            assert!(r.reached_open && saw_open_zero_trips, "{owner:?}: full-open did not run cleanly under 0.40 N·m");
            assert!(r.obstacle_hit, "{owner:?}: preopen never reached the 0.25 N·m obstacle");
            assert!(saw_preopen_force_trip, "{owner:?}: preopen did not latch the 0.2 N·m tick force cap at 0.25 N·m");
            assert!(
                r.preopen_max_j7 <= r.obstacle_j7 + 0.05,
                "{owner:?}: preopen drove past the 0.2 N·m obstacle ({:.3} > {:.3})",
                r.preopen_max_j7,
                r.obstacle_j7
            );
        }
        if owner == Owner::Legacy {
            assert_eq!(
                saw_preopen_policy,
                Some((GripperCommand::Move, true, Some(0.2))),
                "preopen GripperMotion must carry the 0.2 N·m cap"
            );
        }
        let obs = sup.get_observation().await;
        assert!(obs.gripper.as_ref().is_some_and(|g| g.force_limit_trips >= 1));
        assert_eq!(
            obs.motion_limit.map(|l| (l.reason, l.joint)),
            Some((MotionLimitReason::GripperForce, Some(6)))
        );
        assert_eq!(
            (terminal_action.state.as_str(), terminal_action.code.as_deref()),
            ("failed", Some("GRIPPER_TIMEOUT")),
            "{owner:?}: {terminal_action:?}"
        );
        if let Some(h) = handle {
            h.stop_and_join();
        }
    }
}

#[test]
fn non_grasp_move_rejects_close_torque_override() {
    use armd::model::GripperPolicy;
    use armd::motion::{parse_gripper, GripperCommand, GripperMotion, GripperRequest, Reference};
    use armd::rt_core::broker::{ActionId, Authority, BootId, ClientId, Submit};
    use armd::rt_core::ops::{ChildSpec, ChildTicket, PlanSlot, Primitive, ReleaseFixture};
    use armd::rt_core::requests::actions::{
        prepare_child_gripper_slot, ActionSubmit, BeginMacroSpec, MacroKind, StagedAction, StagedLearn,
    };

    // 1. Standalone REST gripper move still rejects grasp=true.
    assert!(parse_gripper(&json!({"command": "move", "fraction": 0.5, "grasp": true})).is_err());

    // 2. GripperMotion::apply_close_torque_override rejects non-grasp Move, accepts grasp Move.
    let cfg = ArmConfig::rebot_dm();
    let g = cfg.gripper_index().unwrap();
    let policy = GripperPolicy::rebot_dm();
    let non_grasp_req = GripperRequest {
        command: GripperCommand::Move,
        fraction: Some(0.5),
        grasp: false,
        speed: 0.3,
        timeout_s: None,
        tag: None,
    };
    let mut non_grasp = GripperMotion::new(non_grasp_req, policy.clone(), cfg.limits[g].clone(), policy.open_rad, g);
    assert_eq!(
        non_grasp.apply_close_torque_override(Some(0.2)),
        Err("close_torque_nm requires a grasp close")
    );
    assert_eq!(non_grasp.policy.max_close_torque_nm, Some(1.0));

    let grasp_req = GripperRequest {
        command: GripperCommand::Move,
        fraction: Some(0.5),
        grasp: true,
        speed: 0.3,
        timeout_s: None,
        tag: None,
    };
    let mut closing = GripperMotion::new(grasp_req.clone(), policy.clone(), cfg.limits[g].clone(), policy.open_rad, g);
    assert_eq!(closing.apply_close_torque_override(Some(0.2)), Ok(()));
    assert_eq!(closing.policy.max_close_torque_nm, Some(0.2));

    let mut opening = GripperMotion::new(grasp_req, policy.clone(), cfg.limits[g].clone(), policy.closed_rad, g);
    assert_eq!(opening.apply_close_torque_override(Some(0.2)), Ok(()));
    assert_eq!(opening.policy.max_close_torque_nm, Some(1.0));

    // 3. RT Executor broker rejects staged non-grasp Move with close_torque_nm override and
    //    accepts grasp-owned closing Move with the lowered cap.
    let mut inner = SupervisorInner::new(ArmConfig { collision: None, ..ArmConfig::rebot_dm() });
    inner.lease_enabled = false;
    let mut start = [0.0f32; 7];
    for i in 0..6 { start[i] = INSPECT[i] as f32; }
    start[6] = policy.open_rad;
    inner.commanded_positions = start.to_vec();
    inner.measured_positions = start.to_vec();
    inner.target_positions = start.to_vec();
    let stamp = inner.current_admission_stamp();
    SupervisorInner::enable_torque(inner.check_admission(stamp).unwrap()).unwrap();
    inner.tick(0.02);
    inner.register_live_connection(1).unwrap();
    inner.prewarm_rt_buffers();
    let boot = BootId(19);
    let (mut fx, mut broker, _tw, _stop) = ReleaseFixture::new(
        inner, boot, armd::rt_core::broker::Capacities::default(),
    );
    for _ in 0..4 { fx.step(); }
    let mut auth = Authority {
        epoch: fx.core.safety.epoch_id(),
        stop_generation: fx.core.stop_gen.load(Ordering::Acquire),
        lease_generation: 0,
        config_revision: fx.core.workspace_revision,
        parent_generation: 0,
    };
    let mut begin = BeginMacroSpec::new(MacroKind::Grasp, boot);
    begin.admission_request_id = 101;
    broker.submit(
        ClientId(1), 1, auth, fx.now() + DEFAULT_ACTION_DEADLINE,
        Submit::Action(ActionSubmit::BeginMacro(begin)),
    ).unwrap();
    fx.step();
    broker.poll(|_, _| true);
    let parent = fx.active().unwrap();
    auth.parent_generation = parent.0;
    let spec = ChildSpec {
        ticket: ChildTicket { parent, child_seq: 1 },
        timeout_s: 10.0,
        timeout_code: "GRASP_TIMEOUT",
        contact: None,
    };

    // Non-grasp Move with 0.2 override -> INVALID_COMMAND, target untouched.
    let mut bad_slot = prepare_child_gripper_slot(
        &start, GripperCommand::Move, Some(0.5), false, 0.3,
        Some(8.0), None, false, spec, StagedLearn::Opening,
    ).unwrap();
    let Primitive::Action(StagedAction::Gripper { close_torque_nm, .. }) = &mut bad_slot.primitive else { unreachable!() };
    *close_torque_nm = Some(0.2);
    let write_bad = |dst: &mut PlanSlot| dst.copy_from(&bad_slot).unwrap();
    let bad_req = broker.submit(
        ClientId(1), 2, auth, fx.now() + DEFAULT_ACTION_DEADLINE,
        Submit::Action(ActionSubmit::InstallChild {
            write: &write_bad, prepared_boot: boot, check_workspace_revision: false,
            calibration_revision: None, grasp_setup_revision: None,
            gripper_calib_revision: None, power_budget_revision: None,
        }),
    ).unwrap();
    let bad_report = fx.step();
    assert_eq!(bad_report.command, Some((bad_req, Err("INVALID_COMMAND"))));
    assert_eq!(fx.core.target_positions, start);
    assert!(fx.core.active_trajectory.is_none());
    broker.poll(|_, _| true);

    // Grasp-owned closing Move with 0.2 override -> accepted and installs 0.2 cap.
    let mut good_slot = prepare_child_gripper_slot(
        &start, GripperCommand::Move, Some(0.5), true, 0.3,
        Some(8.0), None, false, spec, StagedLearn::Opening,
    ).unwrap();
    let Primitive::Action(StagedAction::Gripper { close_torque_nm, .. }) = &mut good_slot.primitive else { unreachable!() };
    *close_torque_nm = Some(0.2);
    let write_good = |dst: &mut PlanSlot| dst.copy_from(&good_slot).unwrap();
    let good_req = broker.submit(
        ClientId(1), 3, auth, fx.now() + DEFAULT_ACTION_DEADLINE,
        Submit::Action(ActionSubmit::InstallChild {
            write: &write_good, prepared_boot: boot, check_workspace_revision: false,
            calibration_revision: None, grasp_setup_revision: None,
            gripper_calib_revision: None, power_budget_revision: None,
        }),
    ).unwrap();
    let good_report = fx.step();
    assert!(matches!(good_report.command, Some((id, Ok(_))) if id == good_req), "{good_report:?}");
    let Some(Reference::Gripper(gm)) = fx.core.active_trajectory.as_ref().map(|t| &t.reference) else {
        panic!("expected active GripperMotion");
    };
    assert_eq!(gm.request.command, GripperCommand::Move);
    assert!(gm.request.grasp);
    assert_eq!(gm.policy.max_close_torque_nm, Some(0.2));
    assert_eq!(fx.active(), Some(ActionId(parent.0)));
    broker.poll(|_, _| true);
}
