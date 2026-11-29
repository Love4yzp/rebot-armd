use std::time::{Duration, Instant};

use armd::driver::rt_contract::*;
use armd::driver::{ArmDriverError, JointTarget, TxBatchOutcome};

pub(super) trait Rig {
    fn adapter(&mut self) -> &mut dyn RtDriverExt;
    fn now(&self) -> Instant;
    fn attempted(&self) -> usize;
}

pub(super) fn zero_tx_allowance(rig: &mut impl Rig, hold: &[JointTarget]) {
    let tx_cutoff = rig.now() + Duration::from_millis(10);
    let before = rig.attempted();
    let adapter = rig.adapter();
    adapter.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff,
        rx_remaining: 0,
        tx_remaining: 0,
    });
    let mask = (1 << hold.len()) - 1;
    assert_eq!(
        adapter.write_stop_hold(hold).unwrap(),
        StopOutput::Deferred { unsent_mask: mask }
    );
    let used = adapter.end_release();
    assert_eq!((used.rx, used.tx), (0, 0));
    assert_eq!(rig.attempted(), before);
}

struct ScriptedSerial {
    now: Instant,
    release: Option<ReleaseIo>,
    attempts: usize,
    used: u16,
    accept: bool,
}

impl Rig for ScriptedSerial {
    fn adapter(&mut self) -> &mut dyn RtDriverExt {
        self
    }

    fn now(&self) -> Instant {
        self.now
    }

    fn attempted(&self) -> usize {
        self.attempts
    }
}

impl RtDriverExt for ScriptedSerial {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::SerialTransaction,
            max_tx_per_release: 2,
            max_rx_per_release: 2,
            worst_unit_time: Duration::from_millis(1),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(50),
            evidence_reads_required: 2,
        }
    }

    fn begin_release(&mut self, mut io: ReleaseIo) {
        io.tx_remaining = io.tx_remaining.min(self.rt_io_bounds().max_tx_per_release);
        self.release = Some(io);
        self.used = 0;
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.release = None;
        ReleaseIoUsed {
            rx: 0,
            tx: self.used,
            rx_drained: false,
        }
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        if let Some(slot) = out.first_mut() {
            *slot = TorqueEvidence::UNKNOWN;
            1
        } else {
            0
        }
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let mask = (1 << hold.len()) - 1;
        if let Some(io) = &mut self.release {
            if self.now < io.tx_cutoff && io.tx_remaining > 0 {
                io.tx_remaining -= 1;
                self.attempts += 1;
                self.used += 1;
                if self.accept {
                    return Ok(StopOutput::Sent { mask });
                }
            }
        }
        Ok(StopOutput::Deferred { unsent_mask: mask })
    }
}

#[test]
fn serial_broadcast_charges_one_attempt_even_when_refused() {
    let mut rig = ScriptedSerial {
        now: Instant::now(),
        release: None,
        attempts: 0,
        used: 0,
        accept: false,
    };
    let hold = [JointTarget::position(0.0), JointTarget::position(0.1)];
    zero_tx_allowance(&mut rig, &hold);

    rig.begin_release(ReleaseIo {
        release_seq: 2,
        tx_cutoff: rig.now + Duration::from_millis(10),
        rx_remaining: 0,
        tx_remaining: 1,
    });
    assert_eq!(
        rig.write_stop_hold(&hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 3 }
    );
    rig.accept = true;
    assert_eq!(
        rig.write_stop_hold(&hold).unwrap(),
        StopOutput::Deferred { unsent_mask: 3 }
    );
    assert_eq!(rig.end_release().tx, 1);
    assert_eq!(rig.attempted(), 1);
}

#[test]
fn expiry_maps_to_existing_transport_faults() {
    let expired = TxBatchOutcome::Expired {
        dropped: 1,
        pending: 0,
    };
    assert_eq!(
        fault_for_tx(expired, IoUnit::CanFrame),
        Some("CAN_TX_STALLED")
    );
    for unit in [IoUnit::SerialTransaction, IoUnit::UdpPacket] {
        assert_eq!(fault_for_tx(expired, unit), Some("DRIVER_WRITE_FAILED"));
        assert_eq!(
            fault_for_tx(TxBatchOutcome::Deferred { pending: 1 }, unit),
            None
        );
        assert_eq!(fault_for_tx(TxBatchOutcome::Complete, unit), None);
    }
}
