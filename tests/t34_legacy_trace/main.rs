use armd::driver::{
    ArmDriver, FashionStarArmDriver, JointTarget, RobStrideArmDriver, TorqueOutcome, TorqueProgress,
};
use armd::transport::{MockCanTransport, MockTransport};

#[test]
fn robstride_legacy_enable_and_motion_trace() {
    let mut driver = RobStrideArmDriver::new(MockCanTransport::new(), vec![1]);
    assert!(matches!(
        driver.begin_torque(true).unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    ));
    driver
        .write_joint_targets(&[JointTarget::position(0.0)])
        .unwrap();
    let frames = driver.can_mut().take_tx_frames();
    assert_eq!(frames.len(), 2);
    assert_eq!(frames[0].id, 0x0300fd01);
    assert_eq!(frames[0].data, [0; 8]);
    assert_eq!(frames[1].id, 0x01800001);
    assert_eq!(frames[1].data, [0x80, 0, 0x80, 0, 0x14, 0x7b, 0x33, 0x33]);
}

#[test]
fn fashionstar_legacy_enable_and_motion_trace() {
    let mut driver = FashionStarArmDriver::new(MockTransport::new(), vec![1]);
    assert!(matches!(
        driver.begin_torque(true).unwrap(),
        TorqueProgress::Done(TorqueOutcome::Unconfirmed)
    ));
    driver
        .write_joint_targets(&[JointTarget::position(0.0)])
        .unwrap();
    assert_eq!(
        driver.transport_mut().take_tx(),
        [0x12, 0x4c, 0x1a, 2, 1, 1, 0x7c, 0x12, 0x4c, 8, 7, 1, 0, 0, 20, 0, 0xe8, 3, 0x6d,]
    );
}
