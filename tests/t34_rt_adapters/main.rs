#[path = "../drivers/rt_contract_conformance.rs"]
mod rt_contract_conformance;

mod can;
mod serial;

use std::time::{Duration, Instant};

use armd::driver::rt_contract::{ReleaseIo, TorqueEvidence, TorqueReg};
use armd::driver::{ArmDriver, DisableKind, DisableProtectiveReason};

fn begin(driver: &mut dyn ArmDriver, seq: u64, cutoff: Instant, rx: u16, tx: u16) {
    driver.rt_ext_mut().unwrap().begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: cutoff,
        rx_remaining: rx,
        tx_remaining: tx,
    });
}

fn protective() -> DisableKind {
    DisableKind::DisableProtective {
        reason: DisableProtectiveReason::ProcessExit,
    }
}

fn unknown(driver: &dyn ArmDriver, axes: usize) -> Vec<TorqueEvidence> {
    let mut out = vec![
        TorqueEvidence {
            state: TorqueReg::Off,
            request_seq: 17,
            last_torque_tx_seq: 1,
            at: Some(Instant::now()),
            reads: 2,
        };
        axes + 1
    ];
    assert_eq!(
        driver.rt_ext().unwrap().torque_evidence_into(&mut out),
        axes
    );
    assert_eq!(out[axes].state, TorqueReg::Off);
    for e in &out[..axes] {
        assert_eq!(e.state, TorqueReg::Unknown);
        assert_eq!((e.request_seq, e.at, e.reads), (0, None, 0));
    }
    out.truncate(axes);
    out
}

const RELEASE: Duration = Duration::from_millis(10);
