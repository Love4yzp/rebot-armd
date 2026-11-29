use super::*;

#[tokio::test]
async fn adaptive_path_replans_once_and_cancellation_prevents_retry_install() {
    use armd::grasp_select::AdaptiveRevisions;
    use armd::macro_action::{begin_macro_executor, MacroCtx, Stop};
    use armd::motion::{self, GoalFrame, Speed};
    use armd::rt_core::requests::actions::{
        ActionSnapshot, BeginMacroSpec, FinishState, HeldUpdate, MacroKind,
    };

    for cancel in [false, true] {
        let q0 = INSPECT;
        let cfg = base_cfg();
        let mut goal = cfg.arm_model.fk_f32(&q0).unwrap();
        goal.p[0] += 0.01;
        let sup = Arc::new(
            ArmSupervisor::new(cfg).with_driver(Box::new(OffsetFollowDriver::following(&q0, 0.0))),
        );
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            inner
                .check_admission(stamp)
                .and_then(SupervisorInner::enable_torque)
                .unwrap();
            inner.commanded_positions = q0.to_vec();
            inner.measured_positions = q0.to_vec();
            inner.target_positions = q0.to_vec();
        }
        let exec = sup
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
            .await
            .unwrap();
        exec.attach_external_reply_sink(Arc::new(|_, _| {
            armd::rt_core::broker::DeliveryDecision::Delivered
        }));
        tokio::time::sleep(Duration::from_millis(60)).await;
        let dl = Instant::now() + Duration::from_secs(8);
        let snap = ActionSnapshot::capture(&sup, sup.capture_admission_stamp(), dl)
            .await
            .unwrap();
        let mut spec = BeginMacroSpec::new(MacroKind::Grasp, exec.boot());
        spec.macro_deadline = Some(dl);
        spec.check_workspace_revision = true;
        let (id, _) = begin_macro_executor(&sup, &snap.stamp, spec, dl)
            .await
            .unwrap();
        let mctx = MacroCtx {
            sup: sup.clone(),
            id,
            stamp: snap.stamp.admission,
            deadline: dl,
            phase_timeout_s: 4.0,
            timeout_code: "ADAPTIVE_TEST_TIMEOUT",
            timeout_message: "adaptive path retry timed out".into(),
        };
        let mut stale = mctx.snapshot(dl).await.unwrap();
        let seq = stale.owner.macro_state.child_seq;
        // Suppress any request-independent motion. Present the first install with a
        // coherent old plan snapshot whose commanded arm and gripper starts have drifted.
        stale.commanded_positions[0] += 0.003;
        stale.commanded_positions[6] += 0.005;
        stale
            .measured_positions
            .clone_from(&stale.commanded_positions);
        let input = stale.plan_input_in(GoalFrame::EndLink).unwrap();
        let initial = motion::plan_cartesian(&input, goal, Speed::default()).unwrap();
        let revisions = AdaptiveRevisions {
            workspace_revision: stale.env.workspace_revision,
            calibration_revision: stale.env.calibration_revision,
            grasp_setup_revision: stale.env.grasp_setup_revision,
            gripper_calib_revision: stale.env.gripper_calib_revision,
            power_budget_revision: stale.env.power_budget_revision,
        };
        let (started, mut retry) = tokio::sync::mpsc::unbounded_channel();
        let (resume, paused) = std::sync::mpsc::channel();
        let paused = Arc::new(Mutex::new(paused));
        let replan = move |fresh: &motion::PlanInput| {
            started.send((fresh.q0[0], fresh.j7)).unwrap();
            if cancel {
                paused
                    .lock()
                    .unwrap()
                    .recv_timeout(Duration::from_secs(3))
                    .unwrap();
            }
            Ok(motion::plan_cartesian(fresh, goal, Speed::default())?)
        };
        let install = mctx.install_adaptive_path_child(
            "retry_test",
            &stale,
            &input,
            goal,
            initial,
            revisions,
            None,
            replan,
        );
        tokio::pin!(install);
        let observed = tokio::select! {
            start = retry.recv() => start.unwrap(),
            result = &mut install => panic!("adaptive install completed before replanning: {result:?}"),
        };
        assert!(
            (observed.0 - q0[0] as f64).abs() < 1e-6,
            "fresh arm start: {observed:?}"
        );
        assert!(
            (observed.1 - q0[6]).abs() < 1e-6,
            "fresh gripper lock: {observed:?}"
        );
        assert_eq!(
            sup.hub().latest().unwrap().rt.owner.macro_state.child_seq,
            seq
        );
        if cancel {
            mctx.finish(
                FinishState::Cancelled,
                None,
                None,
                None,
                None,
                HeldUpdate::Unchanged,
            )
            .await;
            resume.send(()).unwrap();
            assert!(matches!(install.await, Err((Stop::Cancelled, false))));
            let owner = sup.hub().latest().unwrap().rt.owner;
            assert!(!owner.motion_active, "cancelled retry armed a child");
            assert!(!owner.macro_state.alive);
        } else {
            let result = install.await;
            assert!(result.is_ok(), "adaptive retry must install: {result:?}");
            assert_eq!(
                sup.hub().latest().unwrap().rt.owner.macro_state.child_seq,
                seq + 1
            );
        }
        assert!(retry.try_recv().is_err(), "expected one retry only");
    }
}
