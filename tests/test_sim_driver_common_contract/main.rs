use std::net::UdpSocket;
use std::time::{Duration, Instant};

use armd::driver::{ArmDriver, ArmDriverError, DisableKind, STOPPED_DISABLE_REQUEST_LIFETIME};
#[path = "../common/sim_bootstrap.rs"]
mod sim_bootstrap;

#[test]
fn expired_disable_wins_over_missing_rest_gate_and_feedback() {
    let peer = UdpSocket::bind("127.0.0.1:0").unwrap();
    let (mut driver, _) = sim_bootstrap::connect(&peer, 1, 1);
    driver.set_rt_mode(true);
    // Keep the peer silent after hello so this test still acts without fresh feedback.
    std::thread::sleep(armd::sim_driver::SIM_FEEDBACK_STALE + Duration::from_millis(1));

    driver.rt_ext_mut().unwrap().begin_release(armd::driver::rt_contract::ReleaseIo {
        release_seq: 1,
        tx_cutoff: Instant::now() + Duration::from_secs(1),
        rx_remaining: 0,
        tx_remaining: 0,
    });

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
    driver.rt_ext_mut().unwrap().end_release();
}
