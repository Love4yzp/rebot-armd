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
