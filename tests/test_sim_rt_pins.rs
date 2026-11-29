#![cfg(all(feature = "testing", not(target_arch = "wasm32")))]

use std::net::UdpSocket;
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, DisableKind, DisableProtectiveReason, EnableState, JointTarget, TorqueOutcome,
    TorqueProgress,
};
use armd::sim_driver::SimArmDriver;
use serde_json::{json, Value};

#[path = "common/sim_bootstrap.rs"]
mod sim_bootstrap;

fn peer() -> (UdpSocket, SimArmDriver) {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket
        .set_read_timeout(Some(Duration::from_millis(250)))
        .unwrap();
    let (driver, _) = sim_bootstrap::connect(&socket, 1, 1);
    (socket, driver)
}

fn next_command(socket: &UdpSocket) -> Value {
    let deadline = Instant::now() + Duration::from_millis(250);
    let mut packet = [0; 4096];
    loop {
        assert!(Instant::now() < deadline, "peer received no command");
        let (size, _) = socket.recv_from(&mut packet).unwrap();
        let wire: Value = serde_json::from_slice(&packet[..size]).unwrap();
        if wire["type"] == "cmd" {
            return wire;
        }
    }
}

#[test]
fn target_packet_does_not_request_torque() {
    let (socket, mut driver) = peer();
    driver
        .write_joint_targets(&[JointTarget::position(0.25)])
        .unwrap();
    let wire = next_command(&socket);
    assert!(wire.get("enable").is_none(), "{wire}");
    assert_eq!(wire["targets"][0]["q"], json!(0.25));
}

#[test]
fn missing_disable_observation_finishes_unconfirmed() {
    let (silent_peer, mut driver) = peer();
    assert!(matches!(
        driver
            .begin_disable_torque(DisableKind::DisableProtective {
                reason: DisableProtectiveReason::Thermal
            })
            .unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert_eq!(next_command(&silent_peer)["enable"], json!(false));
    let limit = Instant::now() + Duration::from_secs(1);
    loop {
        match driver.poll_torque(limit).unwrap() {
            TorqueProgress::Done(outcome) => {
                assert!(matches!(outcome, TorqueOutcome::Unconfirmed));
                assert_eq!(driver.enable_state(), EnableState::Unknown);
                break;
            }
            TorqueProgress::Pending { .. } => {
                assert!(Instant::now() < limit, "disable never reached its deadline");
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }
}
