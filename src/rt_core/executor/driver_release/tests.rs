use std::time::{Duration, Instant};

use super::{begin_driver_release, begin_legacy_release_if_needed, end_driver_release};
use crate::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds,
    StopOutput, TorqueEvidence,
};
use crate::driver::zero_offset::ZeroOffsetDriver;
use crate::driver::{ArmDriver, ArmDriverError, JointTarget};
use crate::model::JointState;
use crate::rt_core::executor::{
    executor_admission, AdapterStatus, AdmissionRefusal, ADAPTER_STATUS,
};

struct Probe {
    has_adapter: bool,
    qualification: Result<(), &'static str>,
    bounds: RtIoBounds,
    active: Option<ReleaseIo>,
    legacy_seq: Option<u64>,
    legacy_cap: Option<Instant>,
}

impl Probe {
    fn ready() -> Self {
        Self {
            has_adapter: true,
            qualification: Ok(()),
            bounds: RtIoBounds {
                unit: IoUnit::UdpPacket,
                max_tx_per_release: 3,
                max_rx_per_release: 0,
                worst_unit_time: Duration::from_millis(1),
                stall_limit: Duration::from_millis(100),
                axis_watchdog: None,
                evidence_reads_required: 1,
                exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
            },
            active: None,
            legacy_seq: None,
            legacy_cap: None,
        }
    }
}

impl ArmDriver for Probe {
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        unreachable!("release dispatch must not call legacy RX")
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        unreachable!("release dispatch must not write targets")
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        unreachable!("release dispatch must not change torque")
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        self.qualification
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        self.has_adapter.then_some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        self.has_adapter.then_some(self)
    }

    fn begin_control_release(&mut self, seq: u64) {
        self.legacy_seq = Some(seq);
    }

    fn set_tx_release_deadline(&mut self, cap: Option<Instant>) {
        self.legacy_cap = cap;
    }
}

impl RtDriverExt for Probe {
    fn rt_io_bounds(&self) -> RtIoBounds {
        self.bounds
    }

    fn begin_release(&mut self, io: ReleaseIo) {
        assert!(self.active.replace(io).is_none());
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        assert!(self.active.take().is_some());
        ReleaseIoUsed {
            tx: 0,
            rx: 0,
            rx_drained: true,
        }
    }

    fn torque_evidence_into(&self, _: &mut [TorqueEvidence]) -> usize {
        0
    }

    fn write_stop_hold(&mut self, _: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        unreachable!("release dispatch must not write hold")
    }
}

#[test]
fn admission_requires_adapter_qualification_and_sane_bounds() {
    use AdmissionRefusal::*;

    assert_eq!(executor_admission(&Probe::ready()), Ok(()));
    let mut probe = Probe::ready();
    probe.has_adapter = false;
    let wrapped = ZeroOffsetDriver::new(Box::new(probe), &[]);
    assert_eq!(executor_admission(&wrapped), Err(MissingAdapter));

    let mut probe = Probe::ready();
    probe.qualification = Err("unbounded flush");
    assert_eq!(
        executor_admission(&probe),
        Err(Unqualified("unbounded flush"))
    );

    let mut probe = Probe::ready();
    probe.bounds.worst_unit_time = Duration::ZERO;
    assert_eq!(executor_admission(&probe), Err(InvalidBounds));
    probe.bounds.worst_unit_time = Duration::from_millis(1);
    probe.bounds.stall_limit = Duration::ZERO;
    assert_eq!(executor_admission(&probe), Err(InvalidBounds));

    let mut probe = Probe::ready();
    probe.bounds.max_tx_per_release = 0;
    assert_eq!(executor_admission(&probe), Ok(()));
    probe.bounds.max_rx_per_release = 1;
    assert_eq!(executor_admission(&probe), Err(InvalidBounds));
}

#[test]
fn writer_dispatch_clamps_to_adapter_bounds_and_preserves_pending_hooks() {
    let mut probe = Probe::ready();
    let io = ReleaseIo {
        release_seq: 7,
        tx_cutoff: Instant::now(),
        rx_remaining: 8,
        tx_remaining: 6,
    };

    begin_legacy_release_if_needed(&mut probe, io.release_seq);
    assert!(begin_driver_release(&mut probe, io, io.tx_cutoff, &mut None));
    let actual = probe.active.unwrap();
    assert_eq!(actual.release_seq, 7);
    assert_eq!(actual.tx_cutoff, io.tx_cutoff);
    assert_eq!((actual.rx_remaining, actual.tx_remaining), (0, 3));
    end_driver_release(&mut probe);
    assert!(probe.active.is_none());
    assert_eq!((probe.legacy_seq, probe.legacy_cap), (None, None));

    probe.has_adapter = false;
    begin_legacy_release_if_needed(&mut probe, io.release_seq);
    assert!(!begin_driver_release(&mut probe, io, io.tx_cutoff, &mut None));
    assert!(probe.active.is_none());
    assert_eq!(probe.legacy_seq, Some(7));
    assert_eq!(probe.legacy_cap, Some(io.tx_cutoff));
    end_driver_release(&mut probe);
    assert_eq!(probe.legacy_cap, None);
}

#[test]
fn adapter_table_covers_the_cli_followers() {
    use AdapterStatus::*;

    for (follower, status) in [
        ("rebot-dm", Ready),
        ("sim", Ready),
        ("mock", Ready),
        ("so-arm100", Pending),
        ("so-arm101", if cfg!(target_os = "linux") { Ready } else { Pending }),
        ("rebot-rs", Ready),
        ("fashionstar", if cfg!(target_os = "linux") { Ready } else { Pending }),
        ("star-arm102", if cfg!(target_os = "linux") { Ready } else { Pending }),
    ] {
        assert_eq!(
            ADAPTER_STATUS
                .iter()
                .filter(|(name, _)| *name == follower)
                .copied()
                .collect::<Vec<_>>(),
            [(follower, status)],
        );
    }
    assert_eq!(ADAPTER_STATUS.len(), 8);
}

#[path = "writer_unwind.rs"]
mod writer_unwind;
