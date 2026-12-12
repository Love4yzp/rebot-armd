use super::*;
use armd::macro_action::SubState;

struct IbvsCamera(GateCamera);

impl DetectionSource for IbvsCamera {
    fn mode_info(&self) -> BoxFuture<'_, Result<grasp::ModeInfo, String>> {
        Box::pin(async {
            Ok(grasp::ModeInfo::parse(Some(&json!({
                "mode":"yolo","enabled":true,"instance_id":"sim","models":{"generation":1}
            }))))
        })
    }
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        self.0.inference_enabled()
    }
    fn set_inference(&self, enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        self.0.set_inference(enabled)
    }
    fn next_frame(
        &self,
        after: Option<u64>,
        wait: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            let mut frame = self.0.next_frame(after, wait).await?.unwrap();
            frame.instance_id = Some("sim".into());
            frame.model_generation = Some(1);
            Ok(Some(frame))
        })
    }
}

async fn scene(contact: bool) -> (Arc<ArmSupervisor>, Arc<IbvsCamera>, Value) {
    let (mut cfg, mut setup) = v8_cfg();
    let rot = kinematics::rpy_to_r(0., 52f64.to_radians(), 0.);
    let q = solve_pose(&cfg, Pose::new(rot, [0.30, 0., 0.110]), INSPECT);
    let start = cfg.arm_model.fk(&q);
    // Synthetic wrist mount with optical axis pointing down at the object.
    let rt = kinematics::transpose(&start.r);
    let rec = kinematics::mat_mul(&rt, &[[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]]);
    cfg.camera_mount.q_end_cam = Some(kinematics::r_to_quat(&rec));
    cfg.camera_mount.offset_m = Some(kinematics::mat_vec(&rt, &[0., 0., 0.09]).map(|v| v as f32));
    let opening = armd::model::JawOpening {
        calibrated: true,
        ..armd::model::JawOpening::sim_default()
    };
    let hy = f64::from(opening.opening_m(OBJECT_J7)) / 2.;
    cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(opening);
    setup.ibvs_forward_offset_m = 0.;
    setup.descend_contact_stop_nm = contact.then_some(10.0);
    setup.cx_px = Some(320.);
    setup.cy_px = Some(180.);
    let cal = serde_json::from_value(json!({
        "camera_mount": cfg.camera_mount,
        "intrinsics": {"fx":setup.fx_px,"fy":setup.fy_px,"cx":320,"cy":180,"width":640,"height":360,
                       "k1":0,"k2":0,"k3":0,"p1":0,"p2":0}
    }))
    .unwrap();
    let cam = CamModel::resolved(
        &cfg.arm_model,
        &setup,
        &cfg.camera_mount,
        &armd::camera_orientation::CamView::sensor(),
    );
    let sup = Arc::new(ArmSupervisor::new(cfg));
    sup.set_follower("mock").await;
    let [x, y, _] = start.p;
    let hx = 0.019;
    let mut object = GateCamCfg::box_obj([x, y], [hx, hy], 0.03);
    object.contour_world = Some(vec![
        [x - hx, y - hy],
        [x + hx, y - hy],
        [x + hx, y + hy],
        [x - hx, y + hy],
    ]);
    let camera = Arc::new(IbvsCamera(GateCamera::new(sup.clone(), cam, object)));
    let first = camera.0.build_frame(&start, false);
    let body = json!({"label":"cup","box_norm":first.detections[0].box_norm,
        "frame_id":first.frame_id,"strategy":"ibvs_mask",
        "generation":{"instance_id":"sim","frame_seq":first.frame_id}});
    {
        let mut inner = sup.inner().write().await;
        inner.set_calibration(Some(cal));
        inner.lease_enabled = false;
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        armd::SupervisorInner::enable_torque(admitted).unwrap();
        let mut positions = q.map(|v| v as f32).to_vec();
        positions.push(-3.);
        inner.commanded_positions = positions.clone();
        inner.measured_positions = positions.clone();
        inner.target_positions = positions;
        inner.set_grasp_setup(setup);
    }
    (sup, camera, body)
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Case {
    Normal,
    Stop,
    Fault,
    UnsettledDescent(Option<bool>),
    ContactRetreat,
    UnsettledLift,
}

async fn interrupt(
    sup: &ArmSupervisor,
    id: u64,
    case: Case,
    contact_seq: &mut Option<u32>,
) -> Option<f32> {
    let mut inner = sup.inner().write().await;
    let run = inner.macro_run.as_ref()?;
    if run.sub != SubState::Running || run.id != id {
        return None;
    }
    let seq = run.child.seq;
    let phase = run.phase.as_deref()?;
    if let Some(contact) = *contact_seq {
        assert_eq!(seq, contact + 1, "expected the immediate retreat child");
    } else if case == Case::UnsettledLift {
        if phase != "lift" {
            return None;
        }
    } else if phase != "descend"
        || inner
            .config
            .arm_model
            .fk_f32(&inner.measured_positions)
            .unwrap()
            .p[2]
            >= 0.105
    {
        return None;
    }
    if case == Case::Stop {
        assert!(inner.authorized_stop());
    } else if case == Case::Fault {
        inner.test_latch_watchdog_fault();
    } else if case == Case::ContactRetreat && contact_seq.is_none() {
        assert!(run.child.guard.is_some());
        assert!(inner.end_macro_motion_at_measured(id));
        inner.macro_run.as_mut().unwrap().child.watch.contact_joint = Some(1);
        *contact_seq = Some(seq);
        return None;
    } else {
        // Publish a completed child under the owner lock before wait_child can read it.
        assert!(inner.end_macro_motion_at_measured(id));
        let SubState::Done(done) = &mut inner.macro_run.as_mut().unwrap().sub else {
            panic!("expected a completed child");
        };
        done.settled = match case {
            Case::UnsettledDescent(value) => value,
            _ => Some(false),
        };
    }
    Some(inner.commanded_positions[6])
}

async fn run(case: Case) {
    let (sup, camera, body) = scene(case == Case::ContactRetreat).await;
    let stop = Arc::new(AtomicBool::new(false));
    let (ticker, _, faults, opening) = spawn_ticker(sup.clone(), stop.clone());
    let (id, _) = grasp::start(&sup, sup.capture_admission_stamp(), camera, &body)
        .await
        .unwrap();
    let mut stopped = None;
    let mut contact_seq = None;
    let deadline = Instant::now() + Duration::from_secs(20);
    let status = loop {
        assert!(Instant::now() < deadline, "IBVS macro timeout");
        let obs = sup.get_observation().await;
        let action = obs.action.or(obs.previous_action).unwrap();
        assert_eq!(action.id, id);
        if !action.is_running() {
            break action;
        }
        if case != Case::Normal && stopped.is_none() {
            stopped = interrupt(&sup, id, case, &mut contact_seq).await;
        }
        tokio::time::sleep(Duration::from_millis(2)).await;
    };
    stop.store(true, Ordering::Relaxed);
    ticker.await.unwrap();
    let inner = sup.inner().read().await;
    if case == Case::Fault {
        assert!(inner.safety.fault_code().is_some());
    } else {
        assert_eq!(faults.load(Ordering::Relaxed), 0, "{status:?}");
    }
    let preopen = opening.lock().unwrap().unwrap();
    assert!(preopen < OBJECT_J7);
    if case == Case::Normal {
        assert_eq!(
            (status.state.as_str(), status.holding),
            ("done", Some(true)),
            "{status:?}"
        );
        assert_eq!(inner.held.as_ref().unwrap().label, "cup");
        assert_eq!(inner.measured_positions[6], OBJECT_J7);
        return;
    }
    let expected = if case == Case::Stop {
        ("cancelled", Some("STOPPED"))
    } else if case == Case::Fault {
        ("failed", Some("WATCHDOG"))
    } else {
        ("failed", Some("NOT_SETTLED"))
    };
    assert_eq!(
        (status.state.as_str(), status.code.as_deref()),
        expected,
        "{case:?} {status:?}"
    );
    assert_eq!(inner.commanded_positions[6], stopped.unwrap());
    assert_ne!(status.holding, Some(true));
    assert!(inner.held.is_none());
    assert!(status.post_lift.is_none());
    if case != Case::UnsettledLift {
        assert_eq!(
            inner.commanded_positions[6], preopen,
            "jaw closed after interruption"
        );
    } else {
        assert_eq!(inner.measured_positions[6], OBJECT_J7);
    }
    if case == Case::ContactRetreat {
        assert!(status.motions.iter().any(|m| m.phase == "micro_lift"));
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_named_object_held_after_lift() {
    run(Case::Normal).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_stop_during_descent_prevents_closure() {
    run(Case::Stop).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_unsettled_descent_prevents_closure() {
    run(Case::UnsettledDescent(Some(false))).await;
    run(Case::UnsettledDescent(None)).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_contact_requires_settled_retreat_before_closure() {
    run(Case::ContactRetreat).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_unsettled_lift_cannot_publish_held() {
    run(Case::UnsettledLift).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_watchdog_during_descent_stays_latched_without_closure() {
    run(Case::Fault).await;
}

// Hold the owner lock across completion and injection so the macro sees
// a wider completion value followed by a narrower measured jaw.
#[tokio::test]
async fn ibvs_jaw_narrows_after_child_completion_never_descends() {
    let (sup, camera, body) = scene(false).await;
    let (id, _) = grasp::start(&sup, sup.capture_admission_stamp(), camera, &body)
        .await
        .unwrap();
    let until = Instant::now() + Duration::from_secs(20);
    let mut preopen = None;
    let mut injected = false;
    loop {
        assert!(Instant::now() < until);
        {
            let mut inner = sup.inner().write().await;
            if let Some(run) = inner.macro_run.as_ref().filter(|m| m.sub == SubState::Running) {
                let ticket = run.ticket().unwrap();
                assert_eq!(ticket.parent.0, id);
                if let Some(bound) = preopen {
                    assert_eq!(ticket, bound, "unexpected motion after preopen");
                } else if run.phase.as_deref() == Some("preopen") {
                    preopen = Some(ticket);
                }
            }
            inner.tick(0.02);
            let action = inner.last_action.as_ref().unwrap();
            assert_eq!(action.id, id);
            assert!(inner.held.is_none());
            if !action.is_running() {
                assert!(injected, "{action:?}");
                assert_eq!(
                    (action.state.as_str(), action.code.as_deref()),
                    ("failed", Some("OPENING")),
                    "{action:?}"
                );
                assert_eq!(action.phase.as_deref(), Some("preopen"));
                assert_ne!(action.holding, Some(true));
                // A protective hold may match the injected position, never close past it.
                assert!(inner.commanded_positions[6] <= OBJECT_J7);
                return;
            }
            if let Some(ticket) = preopen {
                assert_eq!(inner.macro_run.as_ref().unwrap().ticket(), Some(ticket));
                if let Some(SubState::Done(done)) = inner.macro_child_state(ticket) {
                    let closed = inner.config.gripper_policy.as_ref().unwrap().closed_rad;
                    assert!(closed - done.gripper_gap_rad.unwrap() < OBJECT_J7);
                    injected = true;
                    inner.measured_positions[6] = OBJECT_J7;
                }
            }
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}
