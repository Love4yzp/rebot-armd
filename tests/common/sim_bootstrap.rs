use std::net::{SocketAddr, UdpSocket};
use std::time::Duration;

use armd::sim_driver::{SimArmDriver, SimCommand, SimMode, SimState};

/// Reply to the driver's startup hello with one state. The caller controls all later
/// datagrams, allowing the fixture to drop or delay command acknowledgements.
pub fn connect(peer: &UdpSocket, dof: usize, session: u64) -> (SimArmDriver, SocketAddr) {
    connect_with_writer(peer, dof, session, 1)
}

pub fn connect_with_writer(
    peer: &UdpSocket,
    dof: usize,
    session: u64,
    writer_id: u64,
) -> (SimArmDriver, SocketAddr) {
    let timeout = peer.read_timeout().unwrap();
    peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let addr = peer.local_addr().unwrap().to_string();
    std::thread::scope(|scope| {
        let responder = scope.spawn(|| {
            let mut packet = [0; 4096];
            let (hello, driver_addr) = loop {
                let (n, driver_addr) = peer.recv_from(&mut packet).unwrap();
                let msg: SimCommand = serde_json::from_slice(&packet[..n]).unwrap();
                if msg.kind == "hello" {
                    break (msg, driver_addr);
                }
            };
            assert_eq!(hello.v, 2);
            let state = SimState {
                v: 2,
                kind: "state".into(),
                session,
                writer_id,
                hello_nonce: Some(hello.seq),
                seq: 1,
                applied_seq: 0,
                enable_seq: 0,
                modes: vec![SimMode::PosVel; dof],
                mode_seq: vec![0; dof],
                enabled: false,
                q: vec![0.0; dof],
                dq: vec![0.0; dof],
                tau: vec![0.0; dof],
                temp: vec![30.0; dof],
                loads: None,
                t: 0.0,
            };
            peer.send_to(&serde_json::to_vec(&state).unwrap(), driver_addr)
                .unwrap();
            driver_addr
        });
        let driver = SimArmDriver::connect(&addr, dof);
        let driver_addr = responder.join().unwrap();
        peer.set_read_timeout(timeout).unwrap();
        (driver.unwrap(), driver_addr)
    })
}
