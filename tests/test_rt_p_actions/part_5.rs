/// `move_relative` `jog: true` on the RT Executor: the slot carries the flag, the installed path
/// ends at its end (no settle), and a default `move_relative` still settles.
#[test]
fn a6_move_relative_jog_slot_skips_settle_on_rt_executor() {
    let (mut fx, mut b, _clock, _stop) = fixture();
    fx.core.rt_executor_owned = true;
    fx.core.prewarm_rt_buffers();

    let run = |fx: &mut Fx, b: &mut Broker<PlanSlot>, seq: u64, body: serde_json::Value| {
        let snap = snap_of(fx);
        let prep = prepare_move_relative(&snap, &body).unwrap();
        let PreparedMoveAction::Cartesian(c) = &prep else { panic!("linear move_relative") };
        let expected = c.resolved.path.duration;
        let slot = prep.to_plan_slot(None).unwrap();
        let jog = slot.jog;
        let mut copy = PlanSlot::default();
        copy.copy_from(&slot).unwrap();
        assert_eq!(copy.jog, jog, "copy_from keeps jog");
        let req = submit_slot_prepared(
            b, ClientId(1), seq, auth(fx), fx.now() + DEFAULT_ACTION_DEADLINE,
            PreparedActionKind::MoveRelativeLinear, BOOT, slot, true, None, None,
        )
        .unwrap();
        let rep = fx.step();
        assert!(matches!(rep.command, Some((r, Ok(_))) if r == req), "{rep:?}");
        let act = fx.active().unwrap();
        let mut ticks = 1usize;
        let ended = loop {
            ticks += 1;
            if let Some(e) = fx.step().ended { break e; }
            assert!(ticks < 400, "action did not end: {:?}", fx.core.last_action);
        };
        assert_eq!(ended, (act, Outcome::Completed));
        drain_all(b);
        (jog, expected, ticks as f64 * DT, fx.core.last_action.as_ref().unwrap().settled)
    };

    let (jog, expected, t, settled) =
        run(&mut fx, &mut b, 1, json!({"frame": "base", "d": [0.02, 0.0, 0.0], "speed": {"linear": 0.09}, "jog": true}));
    assert!(jog);
    assert_eq!(settled, None, "jog: no settle");
    assert!(t <= expected + 2.0 * DT + 1e-9, "jog ends with the path: {t} s vs {expected} s");

    let (jog, expected, t, settled) =
        run(&mut fx, &mut b, 2, json!({"frame": "base", "d": [-0.02, 0.0, 0.0], "speed": {"linear": 0.09}}));
    assert!(!jog);
    assert_eq!(settled, Some(true), "default keeps settle");
    assert!(t >= expected + armd::motion::SETTLE_HOLD_S - 1e-9, "settle hold: {t} s vs {expected} s");
}

/// fix6 1: a camera-frame move carries the camera epoch it was planned in; the RT owner refuses its
/// installation when the camera changed after the broker submission (Cartesian and joint path).
#[test]
fn a6_camera_frame_move_is_refused_at_installation_after_a_camera_change() {
    let (mut fx, mut b, _clock, _stop) = fixture();
    fx.core.rt_executor_owned = true;
    fx.core.prewarm_rt_buffers();
    for (seq, path, kind) in [(1u64, "linear", PreparedActionKind::MoveRelativeLinear), (2, "joint", PreparedActionKind::MoveRelativeJoint)] {
        let snap = snap_of(&fx);
        let prep = prepare_move_relative(&snap, &json!({"frame": "base", "d": [0.02, 0.0, 0.0], "path": path})).unwrap();
        let slot = prep.to_plan_slot(None).unwrap();
        let planned = armd::camera_orientation::epoch();
        let write = |dst: &mut PlanSlot| *dst = slot.clone();
        let req = b.submit(ClientId(1), seq, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, Submit::Action(ActionSubmit::InstallPrepared {
            write: &write, kind, prepared_boot: BOOT, admission_request_id: 0, check_workspace_revision: true,
            poses_revision: None, calibration_revision: None, gripper_calib_revision: None, power_budget_revision: None,
            camera_epoch: Some(planned),
        })).unwrap();
        // the camera changes between the submission and the installation tick
        armd::camera_orientation::calibration_changed();
        let rep = fx.step();
        let refused = format!("{:?}", rep.command);
        assert!(refused.contains("CAMERA_GENERATION_CHANGED") && rep.command.as_ref().is_some_and(|(r, res)| *r == req && res.is_err()), "{path}: {refused}");
        assert!(fx.active().is_none(), "{path}: nothing installed");
        drain_all(&mut b);
    }
    // the planned epoch still current: installed
    let snap = snap_of(&fx);
    let slot = prepare_move_relative(&snap, &json!({"frame": "base", "d": [0.02, 0.0, 0.0]})).unwrap().to_plan_slot(None).unwrap();
    let write = |dst: &mut PlanSlot| *dst = slot.clone();
    let req = b.submit(ClientId(1), 3, auth(&fx), fx.now() + DEFAULT_ACTION_DEADLINE, Submit::Action(ActionSubmit::InstallPrepared {
        write: &write, kind: PreparedActionKind::MoveRelativeLinear, prepared_boot: BOOT, admission_request_id: 0, check_workspace_revision: true,
        poses_revision: None, calibration_revision: None, gripper_calib_revision: None, power_budget_revision: None,
        camera_epoch: Some(armd::camera_orientation::epoch()),
    })).unwrap();
    let rep = fx.step();
    assert!(matches!(rep.command, Some((r, Ok(_))) if r == req), "{rep:?}");
}
