
/// Round 7: a policy-only STOP (no policy running) advances and acknowledges the stop generation
/// without a general stop; mid-switch it must take the SAFE-HOLD path, not `StoppedRecovered`.
#[cfg(all(not(target_arch = "wasm32"), feature = "policy-runtime"))]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn policy_only_stop_mid_switch_is_not_stop_proof() {
    use armd::rt_core::broker::{Authority, Reply};
    use armd::rt_core::requests::lease::ConnectionHandle;
    use armd::rt_core::requests::policy::{EndPolicySpec, PolicyCommand};
    let h = OwnerHarness::start(OwnerKind::Executor, true, TIMEOUT_2000_COUNTS, true, true).await;
    h.register_routed_client(33);
    let exec = h.exec.clone().unwrap();
    h.bus.with(|s| s.motors[0].mute_feedback_after_mode_ack = true);
    let mut plan =
        ModeSwitchPlan::switch_axes(&[(0, ControlMode::Impedance)], ModeSwitchRecovery::FailClosed)
            .unwrap();
    plan.per_axis_timeout = Duration::from_secs(2);
    let sid = h
        .sup
        .start_mode_switch_session(ModeSwitchStartRequest {
            plan,
            admission: h.sup.capture_admission_stamp(),
            operator: OperatorRequirement::Required(OperatorGrant::unenforced()),
            deadline: Instant::now() + Duration::from_secs(4),
            client: ClientId(33),
        })
        .await
        .unwrap();
    let dl = Instant::now() + Duration::from_secs(2);
    while h.bus.with(|s| s.motors[0].ctrl_mode()) != damiao::CTRL_MODE_MIT {
        assert!(Instant::now() < dl, "J1 must switch forward");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    tokio::time::sleep(Duration::from_millis(80)).await;
    assert!(h.sup.poll_mode_switch_session(sid).await.unwrap().unwrap().running);

    let lg = h.sup.lease_generation();
    let conn = ConnectionHandle::try_new(1, "mode-switch-test-client").unwrap();
    exec.open_connection_sync(41).unwrap().unwrap();
    let reply = exec
        .submit_policy_command_async(
            ClientId(41),
            1,
            Authority {
                lease_generation: lg,
                epoch: h.sup.estop_epoch(),
                stop_generation: h.sup.current_stop_gen(),
                config_revision: 0,
                parent_generation: 0,
            },
            Instant::now() + Duration::from_secs(2),
            PolicyCommand::EndPolicy(EndPolicySpec::Stop { connection: conn, lease_generation: lg }),
            |_| {},
        )
        .await
        .unwrap();
    assert!(matches!(reply, Reply::Ack { .. }), "policy stop must be accepted: {reply:?}");
    let dl = Instant::now() + Duration::from_secs(2);
    let done = loop {
        if let Some(s) = h.sup.poll_mode_switch_session(sid).await.unwrap() {
            if !s.running {
                break s.progress;
            }
        }
        assert!(Instant::now() < dl, "switch must end after the policy stop");
        tokio::time::sleep(Duration::from_millis(5)).await;
    };
    assert_eq!(
        done,
        ModeProgress::Ambiguous { failed_joint: 0, reason: ModeSwitchFailure::Stopped },
        "a policy-only STOP must not prove a general stop"
    );
    h.shutdown(true).await;
}
