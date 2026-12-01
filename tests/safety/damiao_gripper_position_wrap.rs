#[tokio::test]
async fn damiao_gripper_position_wrap_faults_without_motion() {
    use armd::safety::FaultCode;

    for (q, late, expected) in [
        (2.487, false, FaultCode::GripperPositionWrapped),
        (-6.32, false, FaultCode::GripperPositionWrapped),
        (2.487, true, FaultCode::GripperPositionWrapped),
        (0.25, false, FaultCode::ServoNoBrake),
    ] {
        let cfg = ArmConfig::rebot_dm();
        let (bus, _) = make_clocked_bus();
        let assert_no_motion = |stage: &str| {
            if expected == FaultCode::GripperPositionWrapped {
                bus.with(|s| {
                    for frame in &s.tx_log {
                        assert!(
                            frame.id == 0x7ff || (frame.id <= 7 && frame.data == damiao::CMD_DISABLE),
                            "unexpected TX frame {stage} at J7={q} (late={late}): {frame:?}",
                        );
                    }
                });
            }
        };
        bus.with(|s| {
            s.motors[6].q = q;
            for motor in &mut s.motors {
                motor.mute_feedback = late;
            }
        });
        let driver = make_dm_driver(bus.clone(), &cfg);
        assert_no_motion("while configuring the fixture");
        bus.with(mit_support::FakeBusState::push_all_feedback);
        let sup = ArmSupervisor::new(cfg);
        sup.try_set_driver(Box::new(driver)).await.unwrap();
        assert_no_motion("during driver mounting");
        if late {
            assert!(sup.get_observation().await.fault.is_none());
            bus.with(|s| {
                for motor in &mut s.motors {
                    motor.mute_feedback = false;
                }
                s.push_all_feedback();
            });
        }
        let obs = sup.tick(0.02).await;
        assert_no_motion("during the startup release");

        let fault = obs.fault.as_ref().expect("out-of-range startup reading must fault");
        assert!((obs.positions[6] - q).abs() < 0.001, "{obs:?}");
        assert_eq!(fault.code, expected, "{}", fault.message);
        assert!(!fault.recoverable);
        assert!(fault.message.contains("gripper"), "{}", fault.message);
        assert!(!obs.is_torqued);
        if expected == FaultCode::GripperPositionWrapped {
            let mut inner = sup.inner().write().await;
            let err = inner.clear_fault().expect_err("wrapped position is still out of range");
            assert!(err.to_string().contains("gripper"), "{err}");
            assert_no_motion("after refusing clear");
            bus.with(|s| {
                s.motors[6].q = 0.022;
                s.push_all_feedback();
            });
            inner.tick(0.02);
            assert_no_motion("after receiving corrected feedback");
            assert_eq!(inner.clear_fault().unwrap(), SafetyState::Idle);
            assert_no_motion("after successful clear");
        }
    }
}
