//! Real-time driver capabilities. The release owner grants allowances and drivers
//! enforce them at their I/O boundary.

use std::time::{Duration, Instant};

use super::{ArmDriverError, JointTarget, TxBatchOutcome};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoUnit {
    CanFrame,
    SerialTransaction,
    UdpPacket,
}

/// Driver TX work funded separately from the ordinary motion allowance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum ExemptTxClass {
    WatchdogContinuity,
    RequestedDisable,
    ClientParkDisable,
    DisableProbe,
    ProtectiveDisable,
}

impl ExemptTxClass {
    pub const COUNT: usize = 5;
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ExemptTxBound {
    pub max_attempts: u16,
    /// Whether this class can exceed the owner's TX cutoff. Driver-local
    /// deadlines and authorization checks still apply.
    pub may_cross_cutoff: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct RtIoBounds {
    pub unit: IoUnit,
    pub max_tx_per_release: u16,
    pub max_rx_per_release: u16,
    pub worst_unit_time: Duration,
    pub axis_watchdog: Option<Duration>,
    pub stall_limit: Duration,
    pub evidence_reads_required: u8,
    /// Indexed by `ExemptTxClass`. Include these attempts as interference
    /// when sizing a release. Zero means the class is unavailable.
    pub exempt_tx: [ExemptTxBound; ExemptTxClass::COUNT],
}

#[derive(Debug, Clone, Copy)]
pub struct ReleaseIo {
    pub release_seq: u64,
    /// Absolute cutoff in the driver's monotonic clock domain.
    pub tx_cutoff: Instant,
    pub rx_remaining: u16,
    pub tx_remaining: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReleaseIoUsed {
    pub rx: u16,
    pub tx: u16,
    pub exempt_tx: [u16; ExemptTxClass::COUNT],
    /// Whether the driver observed an empty input queue.
    pub rx_drained: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TorqueReg {
    On,
    Off,
    Unknown,
}

/// Attributable post-TX torque-state observation. Sequence numbers share a
/// driver-local ordering. For requestless feedback, `request_seq` identifies
/// the causal observation or the acknowledged state transition. Equality with
/// the TX sequence is valid when the observation acknowledges applied state
/// with that sequence. A write receipt alone carries no evidence.
#[derive(Debug, Clone, Copy)]
pub struct TorqueEvidence {
    pub state: TorqueReg,
    pub request_seq: u64,
    pub last_torque_tx_seq: u64,
    pub at: Option<Instant>,
    pub reads: u8,
}

impl TorqueEvidence {
    pub const UNKNOWN: Self = Self {
        state: TorqueReg::Unknown,
        request_seq: 0,
        last_torque_tx_seq: 0,
        at: None,
        reads: 0,
    };
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopOutput {
    Sent { mask: u64 },
    Deferred { unsent_mask: u64 },
    Stalled { axis: u8 },
}

pub trait RtDriverExt {
    fn rt_io_bounds(&self) -> RtIoBounds;

    /// Opens exemption accounting before any owner I/O. Returns whether this
    /// caller opened the scope, so nested polling can leave it to the owner.
    fn begin_release_accounting(&mut self) -> bool { false }

    /// Closes exemption accounting without touching the TX cutoff.
    fn end_release_accounting(&mut self) {}

    /// Begins a release. Each TX started, including a failed attempt, and each
    /// RX unit processed or discarded consumes an allowance. A zero allowance
    /// permits no new budgeted I/O. Declared exempt TX classes have their own
    /// attempt limits and cutoff rules.
    fn begin_release(&mut self, io: ReleaseIo);

    /// Reports consumption and clears the TX cutoff.
    fn end_release(&mut self) -> ReleaseIoUsed;

    /// Copies evidence for the axes that fit in the caller's buffer.
    /// This method performs no I/O and does not allocate.
    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize;

    /// Services stop output subject to the release allowance and the final
    /// transport authorization check.
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError>;
}

pub fn fault_for_tx(outcome: TxBatchOutcome, unit: IoUnit) -> Option<&'static str> {
    match (outcome, unit) {
        (TxBatchOutcome::Expired { .. }, IoUnit::CanFrame) => Some("CAN_TX_STALLED"),
        (TxBatchOutcome::Expired { .. }, _) => Some("DRIVER_WRITE_FAILED"),
        _ => None,
    }
}

/// Preserve the legacy cutoff cleanup for drivers awaiting an adapter.
pub(crate) fn end_driver_release(driver: &mut dyn super::ArmDriver) {
    if let Some(rt) = driver.rt_ext_mut() {
        let _ = rt.end_release();
    } else {
        driver.set_tx_release_deadline(None);
    }
}
