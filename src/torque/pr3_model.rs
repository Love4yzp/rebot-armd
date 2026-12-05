//! PR3 reducer model extensions (keeps `reducer.rs` and `types.rs` under size growth limits):
//! - Vendor-accurate enable handshake deadlines (Feetech 750 ms qualification window -> 800 ms).
//! - Shared `RestPoseEnvelope` verdict input (enforces aggregate `max_total_deviation`,
//!   `support_torque_limits`, `support_load_limits`, and capability fail-closed).
//! - Partial-disable holds in the reducer (replaces shadow-side projection).
//! - Explicit `BootSync` reducer event (replaces direct `apply_live_boot_sync` mutation).
//! - Feetech per-axis position inhibit / isolation masks as fence inputs.
//! - Deferred `ProcessExit` until rest proof holds (scheduled shutdown rest window).

use serde::{Deserialize, Serialize};

use super::reducer::{group_active_channels, is_sample_fresh, predict_group_hold_mask};
use super::types::*;

/// Exact Feetech RT qualification enable window matching `QUALIFICATION_ENABLE_WINDOW` (750 ms).
/// Non-qualification Feetech and all other vendors default to `DEFAULT_ENABLE_DEADLINE_US` (500 ms);
/// active Feetech enable attempts copy their absolute `transition.expires` via `Event::EnableStart::enable_deadline_us`.
pub const FEETECH_QUALIFICATION_ENABLE_DEADLINE_US: u64 = 750 * US_PER_MS;

/// Default enable handshake deadline (µs) when an attempt does not supply an explicit window.
#[inline]
pub const fn enable_deadline_us_for_vendor(_vendor: VendorKind) -> u64 {
    DEFAULT_ENABLE_DEADLINE_US
}

/// Observed live rest-pose gate status carried into the reducer by value (never recomputed).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RestEnvelopeVerdict {
    /// Live rest-pose gate returned `Confirmed`.
    AtRest,
    /// Live rest-pose gate returned `RefusedNonRest` (definitely outside rest envelope;
    /// takes the reset + `TORQUE_OFF_WOULD_DROP` refusal path).
    NotAtRest,
    /// Live rest-pose gate returned `PendingDrainOrWindow` or `StaleOrMissing`
    /// (blocks authorization while pending/stale; NEVER resets rest windows or refuses).
    PendingOrStale,
    /// Live rest-pose gate was not observed (`None` or locally consumed inside Feetech RT).
    Unobserved,
}

#[cfg(not(target_arch = "wasm32"))]
impl RestEnvelopeVerdict {
    /// Lossless by-value mapping from `Option<RestPoseGateStatus>` keeping all 4 states distinct.
    #[inline]
    pub const fn from_rest_pose_gate(
        status: Option<crate::driver::RestPoseGateStatus>,
    ) -> Self {
        use crate::driver::RestPoseGateStatus;
        match status {
            Some(RestPoseGateStatus::Confirmed) => Self::AtRest,
            Some(RestPoseGateStatus::RefusedNonRest) => Self::NotAtRest,
            Some(
                RestPoseGateStatus::PendingDrainOrWindow | RestPoseGateStatus::StaleOrMissing,
            ) => Self::PendingOrStale,
            None => Self::Unobserved,
        }
    }
}

/// Boot/remount synchronization payload ingested as `Event::BootSync` (replaces direct shadow mutation).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct BootSyncParams {
    pub group: u8,
    pub live_is_torqued: bool,
    pub live_stopped: bool,
    pub estop_latched: bool,
    pub has_fault: bool,
    pub failed_hold: bool,
}

/// Handle `Event::BootSync` inside the pure reducer (replaces `shadow.rs::apply_live_boot_sync`).
pub(crate) fn handle_boot_sync(state: &mut TorqueState, sync: BootSyncParams) {
    if sync.group >= state.config.group_count {
        return;
    }
    let grp = &mut state.groups[sync.group as usize];
    grp.faults = TorqueFaultMask::EMPTY;
    if sync.estop_latched {
        grp.faults.insert(TorqueFaultKind::EStop);
    } else if sync.has_fault {
        grp.faults.insert(TorqueFaultKind::Other);
    }
    if sync.failed_hold {
        grp.torque_intent = TorqueIntent::On;
        grp.drive_state = DriveState::FailedHold;
        grp.enable_phase = EnablePhase::FailedHold;
        grp.faults.insert(TorqueFaultKind::EnableFailed);
    } else if sync.live_is_torqued {
        grp.torque_intent = TorqueIntent::On;
        grp.enable_phase = EnablePhase::Armed;
        grp.drive_state = if !grp.faults.is_empty() {
            DriveState::Fault
        } else if sync.live_stopped {
            DriveState::QuickStopActive
        } else {
            DriveState::OperationEnabled
        };
    } else if !grp.faults.is_empty() {
        grp.torque_intent = TorqueIntent::Off;
        grp.drive_state = DriveState::Fault;
        grp.enable_phase = EnablePhase::Idle;
    } else {
        grp.torque_intent = TorqueIntent::Off;
        grp.drive_state = DriveState::SwitchOnDisabled;
        grp.enable_phase = EnablePhase::Idle;
    }
}

/// Handle `Event::AxisFenceUpdate`: records Feetech per-axis position inhibit and isolation masks
/// on the device runtime so enable admission and motion checks honor hardware authority fences.
pub(crate) fn handle_axis_fence_update(
    state: &mut TorqueState,
    device: u8,
    inhibit_mask: ChannelMask,
    isolated_mask: ChannelMask,
) {
    if device >= state.config.device_count {
        return;
    }
    let dev = &mut state.devices[device as usize];
    dev.inhibit_mask = inhibit_mask;
    dev.isolated_mask = isolated_mask;
}

/// Combined active inhibit + isolation fence mask across all devices backing `group`.
#[inline]
pub(crate) fn group_axis_fence_mask(state: &TorqueState, group: u8) -> ChannelMask {
    if group >= state.config.group_count {
        return ChannelMask::EMPTY;
    }
    let devs = state.config.groups[group as usize].devices;
    let mut mask = ChannelMask::EMPTY;
    for d in devs.iter() {
        if d < state.config.device_count {
            let drt = &state.devices[d as usize];
            mask = mask.union(drt.inhibit_mask).union(drt.isolated_mask);
        }
    }
    mask.intersect(group_active_channels(state, group))
}

/// Handle `Event::RestEnvelopeUpdate`: records the observed live rest-pose gate verdict on `group`.
/// ONLY `NotAtRest` (live `RefusedNonRest`) takes the reset/refusal path (`TORQUE_OFF_WOULD_DROP`);
/// `PendingOrStale` and `Unobserved` never reset rest windows or refuse an active `AwaitRestGate`.
pub(crate) fn handle_rest_envelope_update(
    state: &mut TorqueState,
    group: u8,
    verdict: RestEnvelopeVerdict,
    actions: &mut ActionSet,
) {
    if group >= state.config.group_count {
        return;
    }
    let gi = group as usize;
    state.groups[gi].envelope_rest_verdict = Some(verdict);
    if verdict == RestEnvelopeVerdict::NotAtRest {
        let recipients = state.config.groups[gi].recipients;
        for r in recipients.iter() {
            if r < state.config.recipient_count
                && matches!(state.config.recipients[r as usize].role, JointRole::LoadBearing)
            {
                state.rest_windows[r as usize].reset();
            }
        }
        // Revoke any unconsumed AuthorizedForRelease on this group.
        if let Some(tx) = state.groups[gi].disable_tx.as_mut() {
            if !tx.origin.is_protective() && !tx.committed_off {
                if let DisablePhase::AuthorizedForRelease { dispatch_id, .. } = tx.phase {
                    tx.phase = DisablePhase::AwaitRestGate;
                    if let Some(pend) = state.groups[gi].pending_disable_dispatch.as_mut() {
                        if pend.dispatch_id == dispatch_id {
                            pend.tx_still_active = false;
                        }
                    }
                }
            }
        }
        if let Some(tx) = state.groups[gi].disable_tx {
            if !tx.origin.is_protective()
                && !tx.committed_off
                && matches!(tx.phase, DisablePhase::AwaitRestGate)
            {
                let old_tx = state.groups[gi].disable_tx.take().unwrap();
                if let Some(pend) = state.groups[gi].pending_disable_dispatch.as_mut() {
                    if pend.tx_id == old_tx.tx_id {
                        pend.tx_still_active = false;
                    }
                }
                actions.refusals[gi] = Some(RefusalEvent {
                    group,
                    code: RefusalCode::TorqueOffWouldDrop,
                    channel: None,
                });
            }
        }
    }
}

/// True when the observed live rest-pose gate explicitly forbids rest-gate authorization
/// (`NotAtRest` or `PendingOrStale`). `AtRest` and `Unobserved` do not block.
#[inline]
pub(crate) fn envelope_blocks_rest_gate(state: &TorqueState, group: u8) -> bool {
    group < state.config.group_count
        && matches!(
            state.groups[group as usize].envelope_rest_verdict,
            Some(RestEnvelopeVerdict::NotAtRest | RestEnvelopeVerdict::PendingOrStale)
        )
}

/// Authoritative reducer hold-mask prediction including partial-disable holds for still-enabled
/// `remaining_recipients` during a multi-tick requested disable (replaces shadow-side projection).
pub fn predict_group_hold_mask_with_partial_disable(
    state: &TorqueState,
    group: u8,
    now_us: u64,
) -> ChannelMask {
    let mut mask = predict_group_hold_mask(state, group, now_us);
    if !mask.is_empty() || group >= state.config.group_count {
        return mask;
    }
    let gi = group as usize;
    if let Some(pend) = state.groups[gi].pending_disable_dispatch {
        if pend.kind == DisableKind::Requested && !pend.remaining_recipients.is_empty() {
            for r in pend.remaining_recipients.iter() {
                if let Some(rcfg) = state.config.recipients.get(r as usize) {
                    for ch in rcfg.channels.iter() {
                        let ci = ch as usize;
                        if ci < state.config.channel_count as usize {
                            let ch_cfg = &state.config.channels[ci];
                            let rt = &state.joints[ci];
                            let fresh = rt
                                .last_sample_us
                                .is_some_and(|ts| is_sample_fresh(ts, now_us, ch_cfg.max_capture_age_us));
                            if rt.captured_position_rad.is_some() && fresh {
                                mask.insert(ch);
                            }
                        }
                    }
                }
            }
        }
    }
    mask
}

/// True when `group` has an active partial requested disable whose remaining recipients still cover
/// every channel in `channels` (used for `write_hold` parity during multi-tick disable).
#[inline]
pub(crate) fn partial_disable_covers_channels(
    state: &TorqueState,
    group: u8,
    channels: ChannelMask,
) -> bool {
    if group >= state.config.group_count || channels.is_empty() {
        return false;
    }
    let Some(pend) = state.groups[group as usize].pending_disable_dispatch else {
        return false;
    };
    if pend.kind != DisableKind::Requested || pend.remaining_recipients.is_empty() {
        return false;
    }
    let mut remaining_channels = ChannelMask::EMPTY;
    for r in pend.remaining_recipients.iter() {
        if let Some(rcfg) = state.config.recipients.get(r as usize) {
            remaining_channels = remaining_channels.union(rcfg.channels);
        }
    }
    channels.is_subset_of(remaining_channels)
}

/// Handle `Event::ProcessExitDeferred`: records a scheduled ProcessExit shutdown that defers
/// protective disable until rest proof holds (within `deadline_us`), matching Feetech's
/// `rt_begin_shutdown_rest` proof window (`shutdown_rest.rs:8`).
pub(crate) fn handle_process_exit_deferred(
    state: &mut TorqueState,
    group: u8,
    deadline_us: u64,
    now_us: u64,
) {
    if group >= state.config.group_count {
        return;
    }
    let gi = group as usize;
    if state.groups[gi].torque_intent == TorqueIntent::Off {
        return;
    }
    state.groups[gi].process_exit_deferred = true;
    state.groups[gi].process_exit_deadline_us = deadline_us.max(now_us);
}

/// Check if a deferred `ProcessExit` on `group` has reached rest proof (every load-bearing
/// recipient passes the K=3 rest gate without envelope violation) and should release protective disable.
pub(crate) fn deferred_process_exit_proof_holds(
    state: &TorqueState,
    group: u8,
    now_us: u64,
) -> bool {
    if group >= state.config.group_count {
        return false;
    }
    let gi = group as usize;
    let grp = &state.groups[gi];
    if !grp.process_exit_deferred || now_us >= grp.process_exit_deadline_us {
        return false;
    }
    if envelope_blocks_rest_gate(state, group) {
        return false;
    }
    let grp_cfg = state.config.groups[gi];
    let probe_tx = DisableTransaction {
        tx_id: 0,
        origin: DisableOrigin::ProtectiveProcessExit,
        phase: DisablePhase::AwaitRestGate,
        started_us: now_us,
        deadline_us: grp.process_exit_deadline_us,
        auth_generation: grp.stop_generation,
        recipient_mask: grp_cfg.recipients,
        explicit_release_authorized: false,
        committed_off: false,
        repeats_completed: 0,
        next_repeat_at_us: 0,
        last_dispatched_release_id: None,
        sent_mask: ChannelMask::EMPTY,
        ambiguous_mask: ChannelMask::EMPTY,
        failed_mask: ChannelMask::EMPTY,
        deferred_mask: ChannelMask::EMPTY,
    };
    for r in grp_cfg.recipients.iter() {
        if !super::reducer::recipient_passes_gate(state, r, &probe_tx, now_us) {
            return false;
        }
    }
    true
}
