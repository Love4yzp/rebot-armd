#![cfg(not(target_arch = "wasm32"))]

use std::net::UdpSocket;
use std::time::Duration;

use armd::sim_driver::{SimArmDriver, SimCommand};

const NO_HELLO_REPLY: &str = "Simulator did not answer the protocol v2 hello. Update rebot-sim to protocol v2 and check that it is running.";

fn peer_socket() -> UdpSocket {
    let peer = UdpSocket::bind("127.0.0.1:0").unwrap();
    peer.set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    peer
}

fn connect_error(addr: &str) -> std::io::Error {
    SimArmDriver::connect(addr, 3)
        .err()
        .expect("connect must fail")
}

#[test]
fn connect_times_out_without_a_peer() {
    let peer = peer_socket();
    let addr = format!("udp://{}", peer.local_addr().unwrap());
    drop(peer);
    let err = connect_error(&addr);
    assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
    assert_eq!(err.to_string(), NO_HELLO_REPLY);
}

#[test]
fn connect_times_out_when_a_v1_peer_ignores_hello() {
    let peer = peer_socket();
    let addr = format!("udp://{}", peer.local_addr().unwrap());
    let responder = std::thread::spawn(move || {
        let mut packet = [0; 4096];
        let (n, _) = peer.recv_from(&mut packet).unwrap();
        let hello: SimCommand = serde_json::from_slice(&packet[..n]).unwrap();
        assert_eq!(hello.kind, "hello");
        assert_eq!(hello.v, 2);
        peer
    });
    let err = connect_error(&addr);
    let _peer = responder.join().unwrap();
    assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
    assert_eq!(err.to_string(), NO_HELLO_REPLY);
}

#[test]
fn connect_reports_the_existing_error_for_v1_state() {
    let peer = peer_socket();
    let addr = format!("udp://{}", peer.local_addr().unwrap());
    let responder = std::thread::spawn(move || {
        let mut packet = [0; 4096];
        let (_, driver_addr) = peer.recv_from(&mut packet).unwrap();
        peer.send_to(br#"{"v":1,"type":"state","seq":1}"#, driver_addr)
            .unwrap();
    });
    let err = connect_error(&addr);
    responder.join().unwrap();
    assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
    assert_eq!(err.to_string(), "update rebot-sim to protocol v2");
}
