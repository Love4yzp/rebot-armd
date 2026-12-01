use super::*;
use armd::driver::ext::{RequestedDisableContext, RequestedDisableOpKey, RequestedDisablePark};
use armd::driver::zero_offset::ZeroOffsetDriver;

fn req_ctx(
    owner_generation: u64,
    op_seq: u64,
    attempt_id: u64,
    logical_started_at: Instant,
    attempt_started_at: Instant,
    park: Option<RequestedDisablePark>,
) -> RequestedDisableContext {
    RequestedDisableContext {
        key: RequestedDisableOpKey { owner_generation, op_seq },
        attempt_id,
        logical_started_at,
        attempt_started_at,
        owner_epoch: 1,
        lease_gen: None,
        stop_gen: Some(0),
        park,
    }
}

fn with_ctx<R>(
    drv: &mut dyn ArmDriver,
    ctx: Option<RequestedDisableContext>,
    f: impl FnOnce(&mut dyn ArmDriver) -> R,
) -> R {
    drv.tx_mut().set_requested_disable_context(ctx);
    let out = f(drv);
    drv.tx_mut().set_requested_disable_context(None);
    out
}

fn in_rel<R>(
    drv: &mut dyn ArmDriver,
    bus: &Bus,
    seq: u64,
    f: impl FnOnce(&mut dyn ArmDriver, ReleaseIo) -> R,
) -> R {
    let io = bus.release(seq, 3, 64);
    drv.rt_ext_mut().unwrap().begin_release(io);
    let out = f(drv, io);
    drv.rt_ext_mut().unwrap().end_release();
    out
}

fn assert_err<T: std::fmt::Debug>(res: Result<T, ArmDriverError>, code: &'static str) {
    assert!(matches!(res, Err(ArmDriverError::ProtocolStatic(c)) if c == code), "expected {code}, got {res:?}");
}

fn confirm_rest(drv: &mut FeetechArmDriver<Bus>, bus: &Bus, mut seq: u64, install_gate: bool) -> u64 {
    let mut states = Vec::with_capacity(1);
    let mut gate_set = !install_gate;
    for _ in 0..20 {
        let confirmed = in_rel(drv, bus, seq, |d, io| {
            d.rt_ext_mut().unwrap().read_executor_step2_feedback(&mut states, io.tx_cutoff).unwrap().unwrap();
            if !gate_set {
                let mut rest_positions = [0.0; armd::rt_core::mailbox::MAX_DOF];
                rest_positions[0] = states[0].position;
                d.set_stopped_disable_gate(StoppedDisableGate {
                    safety_stopped: Arc::new(AtomicBool::new(true)),
                    has_resting_pose: true,
                    arm_joints: [0; armd::rt_core::mailbox::MAX_DOF],
                    arm_joints_len: 1,
                    rest_positions,
                    rest_pose_tolerance_rad: 0.05,
                });
                d.set_rest_envelope(matching_rest_envelope(
                    [0; armd::rt_core::mailbox::MAX_DOF],
                    1,
                    rest_positions,
                    0.05,
                ));
                gate_set = true;
            }
            let ok = d.rest_pose_gate_status() == RestPoseGateStatus::Confirmed;
            d.rt_ext_mut().unwrap().service_post_output().unwrap();
            ok
        });
        bus.clock.inner.advance(RELEASE_PERIOD);
        seq += 1;
        if confirmed { return seq; }
    }
    panic!("rest pose gate never confirmed");
}

fn setup_enabled_at_rest(bus: &Bus) -> (FeetechArmDriver<Bus>, u64) {
    let mut drv = driver(bus, false);
    let seq = enable(&mut drv, bus, false);
    let seq = confirm_rest(&mut drv, bus, seq, true);
    (drv, seq)
}

fn run_keyed_disable(
    drv: &mut dyn ArmDriver,
    bus: &Bus,
    start_seq: u64,
    ctx: RequestedDisableContext,
    park_stop: Option<Option<u64>>,
) -> (TorqueOutcome, u64) {
    for offset in 0..30 {
        let seq = start_seq + offset;
        let done = in_rel(drv, bus, seq, |d, io| {
            let p = with_ctx(d, Some(ctx), |d| match (offset, park_stop) {
                (0, Some(sg)) => d.begin_client_park_disable(Some(64), sg),
                (0, None) => d.begin_disable_torque_budgeted(
                    DisableKind::DisableRequested { started_at: ctx.attempt_started_at },
                    64,
                ),
                _ => d.poll_torque_budgeted(io.tx_cutoff, 64),
            })
            .unwrap();
            if let TorqueProgress::Done(o) = p { return Some(o); }
            with_ctx(d, Some(ctx), |d| d.rt_ext_mut().unwrap().service_post_output()).unwrap();
            match with_ctx(d, Some(ctx), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)).unwrap() {
                TorqueProgress::Done(o) => Some(o),
                TorqueProgress::Pending { .. } => None,
            }
        });
        bus.clock.inner.advance(RELEASE_PERIOD);
        if let Some(o) = done { return (o, seq + 1); }
    }
    panic!("keyed requested disable did not terminate");
}

#[test]
fn missing_and_malformed_context_fail_closed_with_zero_tx() {
    let bus = Bus::new(false);
    let (mut drv, seq) = setup_enabled_at_rest(&bus);
    let now = bus.clock.now();
    let kind = DisableKind::DisableRequested { started_at: now };

    no_alloc(|| {
        in_rel(&mut drv, &bus, seq, |d, io| {
            assert_err(d.begin_disable_torque_budgeted(kind, 64), "FEETECH_DISABLE_CONTEXT_MISSING");
            assert_err(d.begin_torque_budgeted(false, 64), "FEETECH_DISABLE_CONTEXT_MISSING");
            assert_err(d.begin_client_park_disable(Some(64), Some(0)), "FEETECH_DISABLE_CONTEXT_MISSING");
            for bad in [
                req_ctx(0, 1, 1, now, now, None),
                req_ctx(1, 0, 1, now, now, None),
                req_ctx(1, 1, 0, now, now, None),
                req_ctx(1, 1, 1, now, now - Duration::from_millis(1), None),
            ] {
                assert_err(with_ctx(d, Some(bad), |d| d.begin_disable_torque_budgeted(kind, 64)), "FEETECH_DISABLE_CONTEXT_INVALID");
            }
            assert!(!d.torque_transition_pending());
            let valid = req_ctx(1, 1, 1, now, now, None);
            assert!(matches!(with_ctx(d, Some(valid), |d| d.begin_disable_torque_budgeted(kind, 64)), Ok(TorqueProgress::Pending { .. })));
            assert_err(d.poll_torque_budgeted(io.tx_cutoff, 64), "FEETECH_DISABLE_CONTEXT_MISSING");
            assert_err(d.rt_ext_mut().unwrap().service_post_output(), "FEETECH_DISABLE_CONTEXT_MISSING");
            assert!(d.torque_transition_pending());
        });
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 0);
    assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 1);
}

#[test]
fn distinct_and_stale_keys_cannot_read_terminal_or_reset_active_deadline() {
    let bus = Bus::new(false);
    let (mut drv, mut seq) = setup_enabled_at_rest(&bus);
    let t0 = bus.clock.now();
    let k1 = req_ctx(1, 1, 1, t0, t0, None);
    let kind1 = DisableKind::DisableRequested { started_at: t0 };

    // Start K1 and send write while silencing replies so K1 stays in Verify.
    in_rel(&mut drv, &bus, seq, |d, _| {
        assert!(matches!(with_ctx(d, Some(k1), |d| d.begin_disable_torque_budgeted(kind1, 64)).unwrap(), TorqueProgress::Pending { .. }));
        bus.wire.lock().unwrap().silent_mask = 1;
        with_ctx(d, Some(k1), |d| d.rt_ext_mut().unwrap().service_post_output()).unwrap();
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 1);

    // Mid-window: distinct K2 and tampered attempt_started_at on K1 fail closed without resetting deadline.
    bus.clock.inner.advance(Duration::from_millis(400));
    seq += 1;
    let t_mid = bus.clock.now();
    let k2_foreign = req_ctx(1, 2, 1, t_mid, t_mid, None);
    let k1_tampered = req_ctx(1, 1, 1, t0, t_mid, None);
    no_alloc(|| {
        in_rel(&mut drv, &bus, seq, |d, io| {
            let kind_mid = DisableKind::DisableRequested { started_at: t_mid };
            assert_err(with_ctx(d, Some(k2_foreign), |d| d.begin_disable_torque_budgeted(kind_mid, 64)), "FEETECH_DISABLE_CONTEXT_MISMATCH");
            assert_err(with_ctx(d, Some(k2_foreign), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)), "FEETECH_DISABLE_CONTEXT_MISMATCH");
            assert_err(with_ctx(d, Some(k1_tampered), |d| d.begin_disable_torque_budgeted(kind1, 64)), "FEETECH_DISABLE_CONTEXT_MISMATCH");
        });
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 1);

    // Past t0 + 1000 ms (before t_mid + 1000 ms): K1 expires Unconfirmed.
    bus.clock.inner.advance(Duration::from_millis(605));
    seq += 1;
    in_rel(&mut drv, &bus, seq, |d, io| {
        assert!(matches!(with_ctx(d, Some(k1), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)).unwrap(), TorqueProgress::Done(TorqueOutcome::Unconfirmed)));
    });

    // Unsilence, confirm rest, run K2 to Confirmed, then verify terminal idempotency (0 TX) & stale/distinct rejection.
    bus.wire.lock().unwrap().silent_mask = 0;
    bus.wire.lock().unwrap().regs[0][TORQUE] = 1;
    seq = confirm_rest(&mut drv, &bus, seq + 1, false);
    let t2 = bus.clock.now();
    let k2 = req_ctx(1, 2, 1, t2, t2, None);
    let kind2 = DisableKind::DisableRequested { started_at: t2 };
    let (outcome, next_seq) = run_keyed_disable(&mut drv, &bus, seq, k2, None);
    assert_eq!(outcome, TorqueOutcome::Confirmed);
    assert_eq!(bus.wire.lock().unwrap().disables, 2);

    let before = bus.observed();
    let k3 = req_ctx(1, 3, 1, bus.clock.now(), bus.clock.now(), None);
    no_alloc(|| {
        in_rel(&mut drv, &bus, next_seq, |d, io| {
            for _ in 0..2 {
                assert!(matches!(with_ctx(d, Some(k2), |d| d.begin_disable_torque_budgeted(kind2, 64)).unwrap(), TorqueProgress::Done(TorqueOutcome::Confirmed)));
                assert!(matches!(with_ctx(d, Some(k2), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)).unwrap(), TorqueProgress::Done(TorqueOutcome::Confirmed)));
            }
            assert_err(with_ctx(d, Some(k3), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)), "FEETECH_DISABLE_CONTEXT_MISMATCH");
            assert_err(with_ctx(d, Some(k1), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)), "FEETECH_DISABLE_CONTEXT_STALE");
            assert_err(with_ctx(d, Some(k1), |d| d.begin_disable_torque_budgeted(kind1, 64)), "FEETECH_DISABLE_CONTEXT_STALE");
        });
    });
    assert_eq!(bus.observed(), before, "terminal duplicate reads must perform zero bus I/O");

    // Re-enable supersedes K2 so replaying K2 cannot report Confirmed while energized.
    let after_en = enable(&mut drv, &bus, false);
    in_rel(&mut drv, &bus, after_en, |d, io| {
        assert_err(with_ctx(d, Some(k2), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)), "FEETECH_DISABLE_CONTEXT_STALE");
        assert_err(with_ctx(d, Some(k2), |d| d.begin_disable_torque_budgeted(kind2, 64)), "FEETECH_DISABLE_CONTEXT_STALE");
    });
}

#[test]
fn owner_retry_explicit_time_preserves_short_write_and_protective_priority() {
    let bus = Bus::new(false);
    let (mut drv, mut seq) = setup_enabled_at_rest(&bus);
    let t0 = bus.clock.now();
    let k1 = req_ctx(1, 1, 1, t0, t0, None);
    let kind1 = DisableKind::DisableRequested { started_at: t0 };

    // Short write on REG_TORQUE_ENABLE keeps requested disable Pending/Unconfirmed, never Confirmed.
    bus.wire.lock().unwrap().short_register = Some(REG_TORQUE_ENABLE);
    in_rel(&mut drv, &bus, seq, |d, io| {
        assert!(matches!(with_ctx(d, Some(k1), |d| d.begin_disable_torque_budgeted(kind1, 64)).unwrap(), TorqueProgress::Pending { .. }));
        with_ctx(d, Some(k1), |d| d.rt_ext_mut().unwrap().service_post_output()).unwrap();
        assert!(d.disable_frames_dispatched());
        assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 1);
        assert!(matches!(with_ctx(d, Some(k1), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)).unwrap(), TorqueProgress::Pending { .. }));
    });

    // Attempt 1 expires Unconfirmed; duplicate returns Unconfirmed with 0 bus I/O.
    bus.clock.inner.advance(Duration::from_millis(1005));
    seq += 1;
    in_rel(&mut drv, &bus, seq, |d, io| {
        assert!(matches!(with_ctx(d, Some(k1), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)).unwrap(), TorqueProgress::Done(TorqueOutcome::Unconfirmed)));
        let obs = bus.observed();
        assert!(matches!(with_ctx(d, Some(k1), |d| d.begin_disable_torque_budgeted(kind1, 64)).unwrap(), TorqueProgress::Done(TorqueOutcome::Unconfirmed)));
        assert_eq!(bus.observed(), obs);
    });

    // Owner-admitted retry (attempt 2, explicit retry time) under same key K1 confirms (even passing logical started_at).
    seq = confirm_rest(&mut drv, &bus, seq + 1, false);
    let retry_t = bus.clock.now();
    let k1_retry = k1.next_retry(retry_t);
    assert_eq!((k1_retry.key, k1_retry.attempt_id, k1_retry.attempt_started_at), (k1.key, 2, retry_t));
    in_rel(&mut drv, &bus, seq, |d, _| {
        assert!(matches!(with_ctx(d, Some(k1_retry), |d| d.begin_disable_torque_budgeted(kind1, 64)).unwrap(), TorqueProgress::Pending { .. }));
        with_ctx(d, Some(k1_retry), |d| d.rt_ext_mut().unwrap().service_post_output()).unwrap();
    });
    bus.clock.inner.advance(RELEASE_PERIOD);
    let (outcome, seq) = run_keyed_disable(&mut drv, &bus, seq + 1, k1_retry, None);
    assert_eq!(outcome, TorqueOutcome::Confirmed);
    assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 0);
    in_rel(&mut drv, &bus, seq, |d, io| {
        assert_err(with_ctx(d, Some(k1), |d| d.poll_torque_budgeted(io.tx_cutoff, 64)), "FEETECH_DISABLE_CONTEXT_STALE");
    });

    // Protective disable preempts active requested disable without context and blocks new requested disables.
    let seq = enable(&mut drv, &bus, false);
    let seq = confirm_rest(&mut drv, &bus, seq, false);
    let t2 = bus.clock.now();
    let k2 = req_ctx(1, 2, 1, t2, t2, None);
    let k3 = req_ctx(1, 3, 1, t2, t2, None);
    let kind2 = DisableKind::DisableRequested { started_at: t2 };
    in_rel(&mut drv, &bus, seq, |d, _| {
        assert!(matches!(with_ctx(d, Some(k2), |d| d.begin_disable_torque_budgeted(kind2, 64)).unwrap(), TorqueProgress::Pending { .. }));
        let prot = DisableKind::DisableProtective { reason: DisableProtectiveReason::Thermal };
        assert!(matches!(d.begin_disable_torque_budgeted(prot, 64).unwrap(), TorqueProgress::Pending { .. }));
        assert_err(with_ctx(d, Some(k3), |d| d.begin_disable_torque_budgeted(kind2, 64)), "FEETECH_DISABLE_PENDING");
    });
    for s in seq + 1..seq + 20 {
        bus.clock.inner.advance(RELEASE_PERIOD);
        let done = in_rel(&mut drv, &bus, s, |d, io| {
            d.rt_ext_mut().unwrap().service_post_output().unwrap();
            matches!(d.poll_torque_budgeted(io.tx_cutoff, 64).unwrap(), TorqueProgress::Done(TorqueOutcome::Confirmed))
        });
        if done {
            assert_eq!(bus.wire.lock().unwrap().regs[0][TORQUE], 0);
            return;
        }
    }
    panic!("protective disable did not confirm after preempting requested disable");
}

#[test]
fn zero_offset_wrapper_forwards_context_and_enforces_park_metadata() {
    let bus = Bus::new(false);
    let (inner, seq) = setup_enabled_at_rest(&bus);
    let mut wrapped = ZeroOffsetDriver::new(Box::new(inner), &[0.1]);
    let t0 = bus.clock.now();

    let non_park = req_ctx(1, 1, 1, t0, t0, None);
    let wrong_stop = req_ctx(1, 1, 1, t0, t0, Some(RequestedDisablePark { watchdog: false, action_id: Some(7), expected_stop_gen: Some(9) }));
    let client_park = req_ctx(1, 1, 1, t0, t0, Some(RequestedDisablePark { watchdog: false, action_id: Some(7), expected_stop_gen: Some(0) }));
    in_rel(&mut wrapped, &bus, seq, |d, _| {
        assert_err(with_ctx(d, Some(non_park), |d| d.begin_client_park_disable(Some(64), Some(0))), "FEETECH_DISABLE_CONTEXT_MISMATCH");
        assert_err(with_ctx(d, Some(wrong_stop), |d| d.begin_client_park_disable(Some(64), Some(0))), "FEETECH_DISABLE_CONTEXT_MISMATCH");
        assert_err(with_ctx(d, Some(client_park), |d| d.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at: t0 }, 64)), "FEETECH_DISABLE_CONTEXT_MISMATCH");
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 0);

    let (outcome, next_seq) = run_keyed_disable(&mut wrapped, &bus, seq + 1, client_park, Some(Some(0)));
    assert_eq!(outcome, TorqueOutcome::Confirmed);
    assert_eq!(bus.wire.lock().unwrap().disables, 1);
    let before = bus.observed();
    in_rel(&mut wrapped, &bus, next_seq, |d, _| {
        assert!(matches!(with_ctx(d, Some(client_park), |d| d.begin_client_park_disable(Some(64), Some(0))).unwrap(), TorqueProgress::Done(TorqueOutcome::Confirmed)));
    });
    assert_eq!(bus.observed(), before);

    let (inner2, seq2) = setup_enabled_at_rest(&bus);
    let mut wrapped2 = ZeroOffsetDriver::new(Box::new(inner2), &[0.1]);
    let tw = bus.clock.now();
    let wd_ctx = req_ctx(2, 1, 1, tw, tw, Some(RequestedDisablePark { watchdog: true, action_id: Some(9), expected_stop_gen: None }));
    let (wd_outcome, _) = run_keyed_disable(&mut wrapped2, &bus, seq2, wd_ctx, None);
    assert_eq!(wd_outcome, TorqueOutcome::Confirmed);
}

#[test]
fn requested_disable_rejects_stale_stop_at_begin() {
    let bus = Bus::new(false);
    let (mut drv, seq) = setup_enabled_at_rest(&bus);
    drv.set_estop_gate(
        EstopGate::new(Arc::default(), Arc::default())
            .with_owner_stop_gen(Arc::new(AtomicU64::new(1))),
    );
    let now = bus.clock.now();
    let ctx = req_ctx(1, 1, 1, now, now, None);
    in_rel(&mut drv, &bus, seq, |d, _| {
        let begin = with_ctx(d, Some(ctx), |d| {
            d.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at: now }, 64)
        });
        assert_err(begin, "FEETECH_DISABLE_CONTEXT_MISMATCH");
        assert!(!d.torque_transition_pending());
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 0);
}

#[test]
fn requested_disable_rejects_stop_changed_before_egress() {
    let bus = Bus::new(false);
    let (mut drv, seq) = setup_enabled_at_rest(&bus);
    let stop_gen = Arc::new(AtomicU64::new(0));
    drv.set_estop_gate(
        EstopGate::new(Arc::default(), Arc::default()).with_owner_stop_gen(stop_gen.clone()),
    );
    let now = bus.clock.now();
    let ctx = req_ctx(1, 1, 1, now, now, None);
    in_rel(&mut drv, &bus, seq, |d, _| {
        with_ctx(d, Some(ctx), |d| {
            assert!(matches!(
                d.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at: now }, 64),
                Ok(TorqueProgress::Pending { .. })
            ));
            stop_gen.store(1, Ordering::SeqCst);
            assert_err(
                d.rt_ext_mut().unwrap().service_post_output(),
                "FEETECH_DISABLE_CONTEXT_MISMATCH",
            );
            assert!(!d.torque_transition_pending());
        });
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 0);
}

fn install_disable_lease(drv: &mut FeetechArmDriver<Bus>) -> Arc<AtomicU64> {
    let lease_gen = Arc::new(AtomicU64::new(7));
    drv.set_estop_gate(EstopGate::new(Arc::default(), Arc::default()).with_lease_gate(
        armd::rt_core::urgent::LeaseGate::new(lease_gen.clone(), Arc::default(), Arc::default()),
    ));
    drv.tx_ext_mut().unwrap().set_disable_authority(None, Some(7));
    lease_gen
}

#[test]
fn requested_disable_rejects_missing_lease_binding() {
    let bus = Bus::new(false);
    let (mut drv, seq) = setup_enabled_at_rest(&bus);
    install_disable_lease(&mut drv);
    let now = bus.clock.now();
    let ctx = req_ctx(1, 1, 1, now, now, None);
    in_rel(&mut drv, &bus, seq, |d, _| {
        let begin = with_ctx(d, Some(ctx), |d| {
            d.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at: now }, 64)
        });
        assert_err(begin, "FEETECH_DISABLE_CONTEXT_MISMATCH");
        assert!(!d.torque_transition_pending());
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 0);
}

#[test]
fn requested_disable_rejects_replay_after_lease_changes() {
    let bus = Bus::new(false);
    let (mut drv, seq) = setup_enabled_at_rest(&bus);
    let lease_gen = install_disable_lease(&mut drv);
    let now = bus.clock.now();
    let ctx = RequestedDisableContext {
        lease_gen: Some(7),
        ..req_ctx(1, 1, 1, now, now, None)
    };
    let kind = DisableKind::DisableRequested { started_at: now };
    let (outcome, next) = run_keyed_disable(&mut drv, &bus, seq, ctx, None);
    assert_eq!(outcome, TorqueOutcome::Confirmed);

    // Replay carries the original identity, but ownership has changed.
    lease_gen.store(8, Ordering::SeqCst);
    in_rel(&mut drv, &bus, next, |d, io| {
        with_ctx(d, Some(ctx), |d| {
            assert_err(d.poll_torque_budgeted(io.tx_cutoff, 64), "FEETECH_DISABLE_CONTEXT_MISMATCH");
            assert_err(d.begin_disable_torque_budgeted(kind, 64), "FEETECH_DISABLE_CONTEXT_MISMATCH");
        });
    });
    assert_eq!(bus.wire.lock().unwrap().disables, 1);
}

#[test]
fn requested_disable_staging_does_not_survive_refusal_or_terminal_replay() {
    for replay in [false, true] {
        let bus = Bus::new(false);
        let (mut drv, mut seq) = setup_enabled_at_rest(&bus);
        install_disable_lease(&mut drv);
        let now = bus.clock.now();
        let bound = RequestedDisableContext {
            lease_gen: Some(7),
            stop_gen: Some(u64::from(!replay)),
            ..req_ctx(1, 1, 1, now, now, None)
        };
        let kind = DisableKind::DisableRequested { started_at: now };
        if replay {
            let (outcome, next) = run_keyed_disable(&mut drv, &bus, seq, bound, None);
            assert_eq!(outcome, TorqueOutcome::Confirmed);
            drv.tx_ext_mut().unwrap().set_disable_authority(None, Some(7));
            in_rel(&mut drv, &bus, next, |d, _| {
                assert!(matches!(
                    with_ctx(d, Some(bound), |d| d.begin_disable_torque_budgeted(kind, 64)),
                    Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
                ));
            });
            seq = enable(&mut drv, &bus, false);
            seq = confirm_rest(&mut drv, &bus, seq, false);
        } else {
            in_rel(&mut drv, &bus, seq, |d, _| {
                assert_err(
                    with_ctx(d, Some(bound), |d| d.begin_disable_torque_budgeted(kind, 64)),
                    "FEETECH_DISABLE_CONTEXT_MISMATCH",
                );
            });
            bus.clock.inner.advance(RELEASE_PERIOD);
            seq += 1;
        }

        let now = bus.clock.now();
        let unbound = req_ctx(1, 2, 1, now, now, None);
        in_rel(&mut drv, &bus, seq, |d, _| {
            assert!(matches!(
                with_ctx(d, Some(unbound), |d| d.begin_disable_torque_budgeted(
                    DisableKind::DisableRequested { started_at: now },
                    64,
                )),
                Ok(TorqueProgress::Pending { .. })
            ));
        });
        assert_eq!(bus.wire.lock().unwrap().disables, u16::from(replay));
    }
}
