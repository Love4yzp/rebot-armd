//! Per-event-kind shadow comparison counters, diagnostics structs, blackbox formatting,
//! and owner-side tap deduplication state (zero-alloc on RT, off-thread diagnostics).

use serde::{Deserialize, Serialize};

use crate::torque::invariants::Violation;
use crate::torque::shadow::{
    CoverageGapKind, DivergenceCategory, ReviewedPr2Kind, ShadowOwner, ShadowRecord,
    ShadowRecordKind,
};
use crate::torque::types::{DriveState, Event, StopKind, TorqueIntent, WriteKind};

/// Normalized event kind key for per-kind shadow comparison coverage accounting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ShadowEventKind {
    Release,
    TransitionWake,
    CausalSample,
    WriteHold,
    WriteMotion,
    WriteEnable,
    WriteDisableRequested,
    WriteDisableProtective,
    WriteOther,
    HandshakeResult,
    EnableStart,
    EnableCancelledPreTx,
    DisableRequest,
    Stop,
    Estop,
    StopFault,
    StopWatchdog,
    StopLeaseLoss,
    FaultClear,
    Thermal,
    MitOwnershipChange,
    ModeVerified,
    TimeoutReadback,
    MotionCommand,
    SerialTimeout,
    GraspStateUpdate,
    ParkAccepted,
    ParkSettled,
    Panic,
    ProcessExit,
    BusLoss,
    LiveHoldCheckpoint,
    Other,
}

impl ShadowEventKind {
    /// Every event kind variant in canonical reporting order.
    pub const ALL: &'static [ShadowEventKind] = &[
        Self::Release,
        Self::TransitionWake,
        Self::CausalSample,
        Self::WriteHold,
        Self::WriteMotion,
        Self::WriteEnable,
        Self::WriteDisableRequested,
        Self::WriteDisableProtective,
        Self::WriteOther,
        Self::HandshakeResult,
        Self::EnableStart,
        Self::EnableCancelledPreTx,
        Self::DisableRequest,
        Self::Stop,
        Self::Estop,
        Self::StopFault,
        Self::StopWatchdog,
        Self::StopLeaseLoss,
        Self::FaultClear,
        Self::Thermal,
        Self::MitOwnershipChange,
        Self::ModeVerified,
        Self::TimeoutReadback,
        Self::MotionCommand,
        Self::SerialTimeout,
        Self::GraspStateUpdate,
        Self::ParkAccepted,
        Self::ParkSettled,
        Self::Panic,
        Self::ProcessExit,
        Self::BusLoss,
        Self::LiveHoldCheckpoint,
        Self::Other,
    ];

    /// Snake-case field name matching [`EventKindComparisonCounts`] JSON keys.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Release => "release",
            Self::TransitionWake => "transition_wake",
            Self::CausalSample => "causal_sample",
            Self::WriteHold => "write_hold",
            Self::WriteMotion => "write_motion",
            Self::WriteEnable => "write_enable",
            Self::WriteDisableRequested => "write_disable_requested",
            Self::WriteDisableProtective => "write_disable_protective",
            Self::WriteOther => "write_other",
            Self::HandshakeResult => "handshake_result",
            Self::EnableStart => "enable_start",
            Self::EnableCancelledPreTx => "enable_cancelled_pre_tx",
            Self::DisableRequest => "disable_request",
            Self::Stop => "stop",
            Self::Estop => "estop",
            Self::StopFault => "stop_fault",
            Self::StopWatchdog => "stop_watchdog",
            Self::StopLeaseLoss => "stop_lease_loss",
            Self::FaultClear => "fault_clear",
            Self::Thermal => "thermal",
            Self::MitOwnershipChange => "mit_ownership_change",
            Self::ModeVerified => "mode_verified",
            Self::TimeoutReadback => "timeout_readback",
            Self::MotionCommand => "motion_command",
            Self::SerialTimeout => "serial_timeout",
            Self::GraspStateUpdate => "grasp_state_update",
            Self::ParkAccepted => "park_accepted",
            Self::ParkSettled => "park_settled",
            Self::Panic => "panic",
            Self::ProcessExit => "process_exit",
            Self::BusLoss => "bus_loss",
            Self::LiveHoldCheckpoint => "live_hold_checkpoint",
            Self::Other => "other",
        }
    }

    /// Classify a [`ShadowRecord`] into its canonical [`ShadowEventKind`].
    pub fn from_record(rec: &ShadowRecord) -> Self {
        match rec.event {
            Some(Event::Release { .. }) => Self::Release,
            Some(Event::TransitionWake { .. }) => Self::TransitionWake,
            Some(Event::CausalSample(_)) => Self::CausalSample,
            Some(Event::WriteResult(wr)) => match wr.kind {
                WriteKind::Hold => Self::WriteHold,
                WriteKind::Motion => Self::WriteMotion,
                WriteKind::Enable => Self::WriteEnable,
                WriteKind::DisableRequested => Self::WriteDisableRequested,
                WriteKind::DisableProtective => Self::WriteDisableProtective,
                WriteKind::Damp | WriteKind::Refresh | WriteKind::ModeSwitch => Self::WriteOther,
            },
            Some(Event::HandshakeResult { .. }) => Self::HandshakeResult,
            Some(Event::EnableStart { .. }) => Self::EnableStart,
            Some(Event::EnableCancelledPreTx { .. }) => Self::EnableCancelledPreTx,
            Some(Event::DisableRequest { .. }) => Self::DisableRequest,
            Some(Event::Stop { kind, .. }) => match kind {
                StopKind::Stop => Self::Stop,
                StopKind::EStop => Self::Estop,
                StopKind::Fault(_) => Self::StopFault,
                StopKind::Watchdog => Self::StopWatchdog,
                StopKind::LeaseLoss => Self::StopLeaseLoss,
            },
            Some(Event::FaultClear { .. }) => Self::FaultClear,
            Some(Event::Thermal { .. }) => Self::Thermal,
            Some(Event::MitOwnershipChange { .. }) => Self::MitOwnershipChange,
            Some(Event::ModeVerified { .. }) => Self::ModeVerified,
            Some(Event::TimeoutReadback { .. }) => Self::TimeoutReadback,
            Some(Event::MotionCommand { .. }) => Self::MotionCommand,
            Some(Event::SerialTimeout { .. }) => Self::SerialTimeout,
            Some(Event::GraspStateUpdate { .. }) => Self::GraspStateUpdate,
            Some(Event::ParkAccepted { .. }) => Self::ParkAccepted,
            Some(Event::ParkSettled { .. }) => Self::ParkSettled,
            Some(Event::Panic { .. }) => Self::Panic,
            Some(Event::ProcessExit { .. } | Event::ProcessExitDeferred { .. }) => Self::ProcessExit,
            Some(Event::BusLoss { .. }) => Self::BusLoss,
            Some(
                Event::BootSync { .. }
                | Event::AxisFenceUpdate { .. }
                | Event::RestEnvelopeUpdate { .. },
            ) => Self::Other,
            None => {
                if matches!(rec.kind, ShadowRecordKind::CoverageGapOnly) && rec.live.comparable {
                    Self::LiveHoldCheckpoint
                } else {
                    Self::Other
                }
            }
        }
    }
}

/// Coverage state for a single [`ShadowEventKind`] exposed in diagnostics and host reports.
/// Kinds with observed events but no parity comparison are reported as `observed_unchecked`,
/// never `agrees`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKindCoverageStatus {
    #[default]
    NotObserved,
    ObservedUnchecked,
    Agrees,
    Diverged,
}

/// Comparison and divergence totals for a single [`ShadowEventKind`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct EventKindCounters {
    pub events: u64,
    pub comparisons: u64,
    pub unexplained: u64,
    pub reviewed_pr2: u64,
    pub coverage_gaps: u64,
    #[serde(default)]
    pub status: EventKindCoverageStatus,
}

impl EventKindCounters {
    #[inline]
    pub fn refresh_status(&mut self) {
        self.status = if self.unexplained > 0 {
            EventKindCoverageStatus::Diverged
        } else if self.comparisons > 0 {
            EventKindCoverageStatus::Agrees
        } else if self.events > 0 {
            EventKindCoverageStatus::ObservedUnchecked
        } else {
            EventKindCoverageStatus::NotObserved
        };
    }
}

/// Per-event-kind counters exposed under `torque_shadow.comparisons_by_kind` so "0 unexplained"
/// can only be claimed for event kinds with `comparisons >= N` (0 comparisons = "not observed").
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct EventKindComparisonCounts {
    pub release: EventKindCounters,
    pub transition_wake: EventKindCounters,
    pub causal_sample: EventKindCounters,
    pub write_hold: EventKindCounters,
    pub write_motion: EventKindCounters,
    pub write_enable: EventKindCounters,
    pub write_disable_requested: EventKindCounters,
    pub write_disable_protective: EventKindCounters,
    pub write_other: EventKindCounters,
    pub handshake_result: EventKindCounters,
    pub enable_start: EventKindCounters,
    pub enable_cancelled_pre_tx: EventKindCounters,
    pub disable_request: EventKindCounters,
    pub stop: EventKindCounters,
    pub estop: EventKindCounters,
    pub stop_fault: EventKindCounters,
    pub stop_watchdog: EventKindCounters,
    pub stop_lease_loss: EventKindCounters,
    pub fault_clear: EventKindCounters,
    pub thermal: EventKindCounters,
    pub mit_ownership_change: EventKindCounters,
    pub mode_verified: EventKindCounters,
    pub timeout_readback: EventKindCounters,
    pub motion_command: EventKindCounters,
    pub serial_timeout: EventKindCounters,
    pub grasp_state_update: EventKindCounters,
    pub park_accepted: EventKindCounters,
    pub park_settled: EventKindCounters,
    pub panic: EventKindCounters,
    pub process_exit: EventKindCounters,
    pub bus_loss: EventKindCounters,
    pub live_hold_checkpoint: EventKindCounters,
    pub other: EventKindCounters,
}

impl EventKindComparisonCounts {
    /// Immutable view of the counter bucket for `kind`.
    pub fn get(&self, kind: ShadowEventKind) -> EventKindCounters {
        match kind {
            ShadowEventKind::Release => self.release,
            ShadowEventKind::TransitionWake => self.transition_wake,
            ShadowEventKind::CausalSample => self.causal_sample,
            ShadowEventKind::WriteHold => self.write_hold,
            ShadowEventKind::WriteMotion => self.write_motion,
            ShadowEventKind::WriteEnable => self.write_enable,
            ShadowEventKind::WriteDisableRequested => self.write_disable_requested,
            ShadowEventKind::WriteDisableProtective => self.write_disable_protective,
            ShadowEventKind::WriteOther => self.write_other,
            ShadowEventKind::HandshakeResult => self.handshake_result,
            ShadowEventKind::EnableStart => self.enable_start,
            ShadowEventKind::EnableCancelledPreTx => self.enable_cancelled_pre_tx,
            ShadowEventKind::DisableRequest => self.disable_request,
            ShadowEventKind::Stop => self.stop,
            ShadowEventKind::Estop => self.estop,
            ShadowEventKind::StopFault => self.stop_fault,
            ShadowEventKind::StopWatchdog => self.stop_watchdog,
            ShadowEventKind::StopLeaseLoss => self.stop_lease_loss,
            ShadowEventKind::FaultClear => self.fault_clear,
            ShadowEventKind::Thermal => self.thermal,
            ShadowEventKind::MitOwnershipChange => self.mit_ownership_change,
            ShadowEventKind::ModeVerified => self.mode_verified,
            ShadowEventKind::TimeoutReadback => self.timeout_readback,
            ShadowEventKind::MotionCommand => self.motion_command,
            ShadowEventKind::SerialTimeout => self.serial_timeout,
            ShadowEventKind::GraspStateUpdate => self.grasp_state_update,
            ShadowEventKind::ParkAccepted => self.park_accepted,
            ShadowEventKind::ParkSettled => self.park_settled,
            ShadowEventKind::Panic => self.panic,
            ShadowEventKind::ProcessExit => self.process_exit,
            ShadowEventKind::BusLoss => self.bus_loss,
            ShadowEventKind::LiveHoldCheckpoint => self.live_hold_checkpoint,
            ShadowEventKind::Other => self.other,
        }
    }

    pub(crate) fn get_mut(&mut self, kind: ShadowEventKind) -> &mut EventKindCounters {
        match kind {
            ShadowEventKind::Release => &mut self.release,
            ShadowEventKind::TransitionWake => &mut self.transition_wake,
            ShadowEventKind::CausalSample => &mut self.causal_sample,
            ShadowEventKind::WriteHold => &mut self.write_hold,
            ShadowEventKind::WriteMotion => &mut self.write_motion,
            ShadowEventKind::WriteEnable => &mut self.write_enable,
            ShadowEventKind::WriteDisableRequested => &mut self.write_disable_requested,
            ShadowEventKind::WriteDisableProtective => &mut self.write_disable_protective,
            ShadowEventKind::WriteOther => &mut self.write_other,
            ShadowEventKind::HandshakeResult => &mut self.handshake_result,
            ShadowEventKind::EnableStart => &mut self.enable_start,
            ShadowEventKind::EnableCancelledPreTx => &mut self.enable_cancelled_pre_tx,
            ShadowEventKind::DisableRequest => &mut self.disable_request,
            ShadowEventKind::Stop => &mut self.stop,
            ShadowEventKind::Estop => &mut self.estop,
            ShadowEventKind::StopFault => &mut self.stop_fault,
            ShadowEventKind::StopWatchdog => &mut self.stop_watchdog,
            ShadowEventKind::StopLeaseLoss => &mut self.stop_lease_loss,
            ShadowEventKind::FaultClear => &mut self.fault_clear,
            ShadowEventKind::Thermal => &mut self.thermal,
            ShadowEventKind::MitOwnershipChange => &mut self.mit_ownership_change,
            ShadowEventKind::ModeVerified => &mut self.mode_verified,
            ShadowEventKind::TimeoutReadback => &mut self.timeout_readback,
            ShadowEventKind::MotionCommand => &mut self.motion_command,
            ShadowEventKind::SerialTimeout => &mut self.serial_timeout,
            ShadowEventKind::GraspStateUpdate => &mut self.grasp_state_update,
            ShadowEventKind::ParkAccepted => &mut self.park_accepted,
            ShadowEventKind::ParkSettled => &mut self.park_settled,
            ShadowEventKind::Panic => &mut self.panic,
            ShadowEventKind::ProcessExit => &mut self.process_exit,
            ShadowEventKind::BusLoss => &mut self.bus_loss,
            ShadowEventKind::LiveHoldCheckpoint => &mut self.live_hold_checkpoint,
            ShadowEventKind::Other => &mut self.other,
        }
    }

    pub(crate) fn bump_event(&mut self, kind: ShadowEventKind) {
        let slot = self.get_mut(kind);
        slot.events += 1;
        slot.refresh_status();
    }

    pub(crate) fn bump_comparison(&mut self, kind: ShadowEventKind) {
        let slot = self.get_mut(kind);
        slot.comparisons += 1;
        slot.refresh_status();
    }

    pub(crate) fn bump_category(&mut self, kind: ShadowEventKind, cat: DivergenceCategory) {
        let slot = self.get_mut(kind);
        match cat {
            DivergenceCategory::CoverageGap => slot.coverage_gaps += 1,
            DivergenceCategory::ReviewedPr2Only => slot.reviewed_pr2 += 1,
            DivergenceCategory::ExtraAction
            | DivergenceCategory::MissingAction
            | DivergenceCategory::AuthorityRecipientMismatch
            | DivergenceCategory::CausalTimingOrder
            | DivergenceCategory::OutcomeRefusalMismatch
            | DivergenceCategory::InvariantViolation => slot.unexplained += 1,
        }
        slot.refresh_status();
    }
}

/// Taxonomy counters exposed in `/api/v1/diagnostics` (`torque_shadow.taxonomy`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DivergenceTaxonomyCounts {
    pub extra_action: u64,
    pub missing_action: u64,
    pub authority_recipient_mismatch: u64,
    pub causal_timing_order: u64,
    pub outcome_refusal_mismatch: u64,
    pub invariant_violation: u64,
    pub coverage_gap: u64,
    pub reviewed_pr2_only: u64,
}

impl DivergenceTaxonomyCounts {
    pub fn unexplained_total(&self) -> u64 {
        self.extra_action
            .saturating_add(self.missing_action)
            .saturating_add(self.authority_recipient_mismatch)
            .saturating_add(self.causal_timing_order)
            .saturating_add(self.outcome_refusal_mismatch)
            .saturating_add(self.invariant_violation)
    }
}

/// Per-kind coverage gap counters.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CoverageGapCounts {
    pub missing_rx_timestamp: u64,
    pub unmappable_rx_timestamp: u64,
    pub timeout_readback_unavailable: u64,
    pub timeout_readback_out_of_range: u64,
    pub native_mode_assumed: u64,
    pub grasp_force_ceiling_missing: u64,
    pub worker_panic_hook_absent: u64,
    pub bus_loss_device_attribution: u64,
    pub ambiguous_write_outcome_unavailable: u64,
    pub mock_synthetic_sample: u64,
    pub rest_gate_unobserved: u64,
    pub enable_deadline_unobserved: u64,
}

impl CoverageGapCounts {
    pub(crate) fn bump(&mut self, kind: CoverageGapKind) {
        match kind {
            CoverageGapKind::MissingRxTimestamp => self.missing_rx_timestamp += 1,
            CoverageGapKind::UnmappableRxTimestamp => self.unmappable_rx_timestamp += 1,
            CoverageGapKind::TimeoutReadbackUnavailable => self.timeout_readback_unavailable += 1,
            CoverageGapKind::TimeoutReadbackOutOfRange => self.timeout_readback_out_of_range += 1,
            CoverageGapKind::NativeModeAssumed => self.native_mode_assumed += 1,
            CoverageGapKind::GraspForceCeilingMissing => self.grasp_force_ceiling_missing += 1,
            CoverageGapKind::WorkerPanicHookAbsent => self.worker_panic_hook_absent += 1,
            CoverageGapKind::BusLossDeviceAttribution => self.bus_loss_device_attribution += 1,
            CoverageGapKind::AmbiguousWriteOutcomeUnavailable => {
                self.ambiguous_write_outcome_unavailable += 1
            }
            CoverageGapKind::MockSyntheticSample => self.mock_synthetic_sample += 1,
            CoverageGapKind::RestGateUnobserved => self.rest_gate_unobserved += 1,
            CoverageGapKind::EnableDeadlineUnobserved => self.enable_deadline_unobserved += 1,
        }
    }
}

/// Ring & staging overflow diagnostic report.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShadowRingDiagnostics {
    pub capacity: usize,
    pub ring_dropped_records: u64,
    pub ring_overflow_events: u64,
    pub staging_dropped_records: u64,
    pub staging_overflow_events: u64,
    pub first_unverifiable_seq: Option<u64>,
    pub interval_unverifiable: bool,
    #[serde(default)]
    pub driver_staging_undrained_at_exit: u64,
    #[serde(default)]
    pub short_staging_drain_dropped: u64,
    #[serde(default)]
    pub short_staging_drain_events: u64,
    #[serde(default)]
    pub tail_unverifiable: bool,
    pub blackbox_written: u64,
    pub blackbox_dropped: u64,
}

/// Last reducer state snapshot exposed in diagnostics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShadowLastState {
    pub drive_state: DriveState,
    pub torque_intent: TorqueIntent,
    pub release_id: u64,
    pub now_us: u64,
}

/// One structured divergence / violation / overflow entry kept in diagnostics and written to `bb_shadow.jsonl`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShadowDivergenceEntry {
    pub seq: u64,
    pub release_id: u64,
    pub now_us: u64,
    pub owner: ShadowOwner,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub event_kind: Option<ShadowEventKind>,
    pub category: DivergenceCategory,
    pub detail: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub violation: Option<Violation>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub coverage_gap: Option<CoverageGapKind>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reviewed_pr2: Option<ReviewedPr2Kind>,
}

/// JSON payload returned under `"torque_shadow"` in `GET /api/v1/diagnostics`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TorqueShadowDiagnostics {
    pub enabled: bool,
    pub owner: ShadowOwner,
    pub events_processed: u64,
    pub comparisons_total: u64,
    pub unexplained_divergences_total: u64,
    pub taxonomy: DivergenceTaxonomyCounts,
    pub coverage_gaps_by_kind: CoverageGapCounts,
    #[serde(default)]
    pub comparisons_by_kind: EventKindComparisonCounts,
    pub ring: ShadowRingDiagnostics,
    pub last_state: ShadowLastState,
    pub recent_divergences: Vec<ShadowDivergenceEntry>,
}

impl TorqueShadowDiagnostics {
    pub fn disabled(owner: ShadowOwner) -> Self {
        Self {
            enabled: false,
            owner,
            events_processed: 0,
            comparisons_total: 0,
            unexplained_divergences_total: 0,
            taxonomy: DivergenceTaxonomyCounts::default(),
            coverage_gaps_by_kind: CoverageGapCounts::default(),
            comparisons_by_kind: EventKindComparisonCounts::default(),
            ring: ShadowRingDiagnostics {
                capacity: 0,
                ..ShadowRingDiagnostics::default()
            },
            last_state: ShadowLastState::default(),
            recent_divergences: Vec::new(),
        }
    }
}

/// Maximum pending shadow inputs flushed per RT control release.
pub const SHADOW_RT_FLUSH_MAX_INPUTS: usize = 64;

/// Source cause for owner-side `StopKind::Stop` tap deduplication (per cause per generation).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ShadowStopCause {
    UserStop,
    PolicyStop,
    CollisionGuard,
    TorqueGuard,
    EStop,
    Watchdog,
}

/// Source cause for owner-side `StopKind::LeaseLoss` tap deduplication (per cause per generation).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ShadowLeaseLossCause {
    DisplacedLease,
    DisconnectHold,
}

/// Compact `Copy` state embedded in `ShadowRuntime` for lock-free owner tap deduplication
/// (tracks observed `SafetyManager::latched_fault_kinds()` bits, cached default J7 force limit,
/// last emitted `GraspStateUpdate` signature, and per-cause generation dedupe for Stop/LeaseLoss).
#[derive(Debug, Clone, Copy, Default)]
pub struct ShadowTapTracker {
    pub observed_fault_kinds: u16,
    pub default_gripper_force_raw: Option<u16>,
    pub last_grasp_sig: Option<(u8, u32, Option<u16>, bool)>,
    pub last_user_stop_gen: Option<u64>,
    pub last_policy_stop_gen: Option<u64>,
    pub last_collision_guard_gen: Option<u64>,
    pub last_torque_guard_gen: Option<u64>,
    pub last_estop_gen: Option<u64>,
    pub last_watchdog_gen: Option<u64>,
    pub last_displaced_lease_gen: Option<u64>,
    pub last_disconnect_hold_gen: Option<u64>,
}

impl ShadowTapTracker {
    #[inline]
    pub fn reset_faults(&mut self, current_mask: u16) {
        self.observed_fault_kinds = current_mask;
        if (current_mask & crate::safety::FaultKind::Estop.bit()) == 0 {
            self.last_estop_gen = None;
        }
        if (current_mask & crate::safety::FaultKind::WatchdogTimeout.bit()) == 0 {
            self.last_watchdog_gen = None;
        }
    }

    #[inline]
    pub fn reset_stop_and_lease_dedup(&mut self) {
        self.last_user_stop_gen = None;
        self.last_policy_stop_gen = None;
        self.last_collision_guard_gen = None;
        self.last_torque_guard_gen = None;
        self.last_estop_gen = None;
        self.last_watchdog_gen = None;
        self.last_displaced_lease_gen = None;
        self.last_disconnect_hold_gen = None;
    }

    #[inline]
    pub fn should_emit_stop(&mut self, cause: ShadowStopCause, gen: u64) -> bool {
        let slot = match cause {
            ShadowStopCause::UserStop => &mut self.last_user_stop_gen,
            ShadowStopCause::PolicyStop => &mut self.last_policy_stop_gen,
            ShadowStopCause::CollisionGuard => &mut self.last_collision_guard_gen,
            ShadowStopCause::TorqueGuard => &mut self.last_torque_guard_gen,
            ShadowStopCause::EStop => &mut self.last_estop_gen,
            ShadowStopCause::Watchdog => &mut self.last_watchdog_gen,
        };
        if *slot == Some(gen) {
            return false;
        }
        *slot = Some(gen);
        true
    }

    #[inline]
    pub fn should_emit_lease_loss(&mut self, cause: ShadowLeaseLossCause, lease_gen: u64) -> bool {
        let slot = match cause {
            ShadowLeaseLossCause::DisplacedLease => &mut self.last_displaced_lease_gen,
            ShadowLeaseLossCause::DisconnectHold => &mut self.last_disconnect_hold_gen,
        };
        if *slot == Some(lease_gen) {
            return false;
        }
        *slot = Some(lease_gen);
        true
    }

    #[inline]
    pub fn mark_fault_bit(&mut self, bit: u16) {
        self.observed_fault_kinds |= bit;
    }

    #[inline]
    pub fn clear_grasp_dedup(&mut self) {
        self.last_grasp_sig = None;
    }

    /// Returns `true` when this grasp update differs from the last emitted signature.
    #[inline]
    pub fn should_emit_grasp(
        &mut self,
        channel: u8,
        setpoint_rad: f32,
        force_limit_raw: Option<u16>,
        live_sent_accepted: bool,
    ) -> bool {
        if !setpoint_rad.is_finite() {
            return false;
        }
        let sig = (channel, setpoint_rad.to_bits(), force_limit_raw, live_sent_accepted);
        if self.last_grasp_sig == Some(sig) {
            return false;
        }
        self.last_grasp_sig = Some(sig);
        true
    }
}

/// Parity checks for `Event::Stop`, `Event::BusLoss`, and `Event::GraspStateUpdate` (M2):
/// - `Stop` / `BusLoss`: compares resulting stopped/faulted drive state and `torque_intent`.
/// - `GraspStateUpdate`: compares post-step reducer gripper setpoint and force limit against live.
///
/// Returns `Some(detail)` on divergence, `None` when live and reducer agree.
pub(crate) fn check_stop_and_grasp_parity(
    rec: &ShadowRecord,
    post_state: Option<&crate::torque::TorqueState>,
) -> Option<String> {
    let live = &rec.live;
    match rec.event {
        Some(Event::Stop { kind, .. }) => {
            let pred_stopped = match kind {
                StopKind::Stop | StopKind::LeaseLoss => !matches!(
                    rec.post_drive_state,
                    DriveState::OperationEnabled | DriveState::ReadyToSwitchOn
                ),
                StopKind::EStop | StopKind::Watchdog | StopKind::Fault(_) => matches!(
                    rec.post_drive_state,
                    DriveState::Fault
                        | DriveState::FaultReactionActive
                        | DriveState::FailedHold
                        | DriveState::ProtectiveDamping
                        | DriveState::ProtectiveDisabling
                        | DriveState::ProtectiveDisabled
                        | DriveState::SafeHold
                ),
            };
            if pred_stopped != live.live_stopped || rec.post_intent != live.live_intent {
                return Some(format!(
                    "stop parity mismatch ({kind:?}): pred=(state={:?}, stopped={pred_stopped}, intent={:?}) live=(stopped={}, intent={:?})",
                    rec.post_drive_state, rec.post_intent, live.live_stopped, live.live_intent
                ));
            }
            None
        }
        Some(Event::BusLoss { .. }) => {
            let pred_faulted = matches!(
                rec.post_drive_state,
                DriveState::Fault
                    | DriveState::FaultReactionActive
                    | DriveState::FailedHold
                    | DriveState::ProtectiveDamping
                    | DriveState::ProtectiveDisabling
                    | DriveState::ProtectiveDisabled
                    | DriveState::SafeHold
            );
            if pred_faulted != live.live_stopped || rec.post_intent != live.live_intent {
                return Some(format!(
                    "bus_loss parity mismatch: pred=(state={:?}, stopped={pred_faulted}, intent={:?}) live=(stopped={}, intent={:?})",
                    rec.post_drive_state, rec.post_intent, live.live_stopped, live.live_intent
                ));
            }
            None
        }
        Some(Event::GraspStateUpdate { channel, .. }) => {
            let st = post_state?;
            let ch = channel as usize;
            if ch >= st.config.channel_count as usize {
                return Some(format!(
                    "grasp channel out of range: ch={channel} count={}",
                    st.config.channel_count
                ));
            }
            let rt = &st.joints[ch];
            let pred_sp = rt.grasp_setpoint_rad.map(f32::to_bits);
            let pred_fl = rt.grasp_force_limit_raw;
            if pred_sp != live.live_grasp_setpoint_bits || pred_fl != live.live_grasp_force_limit_raw
            {
                return Some(format!(
                    "grasp state mismatch on ch {channel}: pred=(setpoint={:?}, force={:?}, state={:?}) live=(setpoint={:?}, force={:?})",
                    rt.grasp_setpoint_rad,
                    pred_fl,
                    rec.post_drive_state,
                    live.live_grasp_setpoint_bits.map(f32::from_bits),
                    live.live_grasp_force_limit_raw,
                ));
            }
            None
        }
        _ => None,
    }
}

/// Format a divergence JSONL line for `bb_shadow.jsonl`.
pub(crate) fn format_bb_divergence(
    boot: u64,
    t_ms: u64,
    entry: &ShadowDivergenceEntry,
) -> Option<String> {
    let payload = serde_json::json!({
        "boot": boot,
        "t_ms": t_ms,
        "kind": "torque_shadow",
        "event": "divergence",
        "enforced": false,
        "owner": entry.owner,
        "event_kind": entry.event_kind,
        "seq": entry.seq,
        "release_id": entry.release_id,
        "now_us": entry.now_us,
        "category": entry.category,
        "detail": entry.detail,
        "violation": entry.violation,
        "coverage_gap": entry.coverage_gap,
        "reviewed_pr2": entry.reviewed_pr2,
    });
    serde_json::to_string(&payload).ok().map(|mut s| {
        s.push('\n');
        s
    })
}

/// Format a per-kind comparison summary JSONL line for `bb_shadow.jsonl` (written on shutdown flush).
#[allow(clippy::too_many_arguments)]
pub(crate) fn format_bb_summary(
    boot: u64,
    t_ms: u64,
    owner: ShadowOwner,
    events_processed: u64,
    comparisons_total: u64,
    unexplained_divergences_total: u64,
    interval_unverifiable: bool,
    tail_unverifiable: bool,
    driver_staging_undrained_at_exit: u64,
    short_staging_drain_dropped: u64,
    short_staging_drain_events: u64,
    comparisons_by_kind: &EventKindComparisonCounts,
) -> Option<String> {
    let payload = serde_json::json!({
        "boot": boot,
        "t_ms": t_ms,
        "kind": "torque_shadow",
        "event": "summary",
        "enforced": false,
        "owner": owner,
        "events_processed": events_processed,
        "comparisons_total": comparisons_total,
        "unexplained_divergences_total": unexplained_divergences_total,
        "interval_unverifiable": interval_unverifiable,
        "tail_unverifiable": tail_unverifiable,
        "driver_staging_undrained_at_exit": driver_staging_undrained_at_exit,
        "short_staging_drain_dropped": short_staging_drain_dropped,
        "short_staging_drain_events": short_staging_drain_events,
        "comparisons_by_kind": comparisons_by_kind,
    });
    serde_json::to_string(&payload).ok().map(|mut s| {
        s.push('\n');
        s
    })
}
