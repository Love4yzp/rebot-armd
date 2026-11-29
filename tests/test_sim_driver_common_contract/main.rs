use std::net::UdpSocket;
use std::time::Instant;

use armd::driver::{ArmDriver, ArmDriverError, DisableKind, STOPPED_DISABLE_REQUEST_LIFETIME};
use armd::sim_driver::SimArmDriver;

#[test]
fn expired_disable_wins_over_missing_rest_gate_and_feedback() {
    let peer = UdpSocket::bind("127.0.0.1:0").unwrap();
    let mut driver = SimArmDriver::connect(&peer.local_addr().unwrap().to_string(), 1).unwrap();
    driver.set_rt_mode(true);

    assert!(matches!(
        driver.begin_disable_torque(DisableKind::DisableRequested {
            started_at: Instant::now() - STOPPED_DISABLE_REQUEST_LIFETIME,
        }),
        Err(ArmDriverError::DisableRequestExpired)
    ));
    assert!(matches!(
        driver.begin_disable_torque(DisableKind::DisableRequested {
            started_at: Instant::now(),
        }),
        Err(ArmDriverError::TorqueOffWouldDrop)
    ));
    assert!(!driver.torque_transition_pending());
}
