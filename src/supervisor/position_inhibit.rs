//! Owner observation reporting, leased recovery Enable gating, and API refusal details
//! for Feetech per-axis position inhibit latches and isolated silent IDs (T2 milestone B).

use std::time::{Duration, Instant};
use axum::http::StatusCode;
use crate::api::rest::ApiError;
use crate::driver::rt_contract::{AxisIsolationState, AxisPositionInhibit, TorqueEvidence, TorqueReg};
use crate::driver::{ArmDriver, RestEnvelopeViolation, RestPoseGateStatus, STOPPED_DISABLE_FEEDBACK_MAX_AGE};
use crate::model::{
    ArmObservation, BlockingLiveJointDetail, EnableState, GoalWriteOverrunMetrics, HolderLabel,
    IsolatedAxisRecord, PositionInhibitRecord, PositionInhibitRefusalDetails,
    PositionInhibitRefusalKind, PositionInhibitsObservation, RecoveryNotReadyReason, RecoveryPrerequisites,
    FEETECH_POSITION_INHIBITED_CODE,
};
use crate::rt_core::mailbox::MAX_DOF;
use crate::rt_core::safe_hold::SafeHoldSample;
use crate::safety::{FaultCode, FaultReason, SafetyState};
use super::driver_transitions::EnableOrigin;
use super::{SupervisorInner, TorqueIntent};

pub const CODE_DISARM_REQUIRED: &str = crate::driver::rt_contract::RECOVERY_DISARM_REQUIRED;
pub const CODE_REST_REQUIRED: &str = crate::driver::rt_contract::RECOVERY_REST_REQUIRED;
pub const CODE_BLOCKING_STATUS: &str = "FEETECH_POSITION_INHIBITED_BLOCKING_STATUS";
pub const CODE_CALLER_NOT_AUTHORIZED: &str = "FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED";
pub const CODE_RECOVERY_UNCONFIRMED: &str = crate::driver::rt_contract::RECOVERY_UNCONFIRMED;

const RECOVERY_TORQUE_FRESH: Duration = Duration::from_millis(100);
const RECOVERY_REQUIRED_ON_READS: u8 = 2;
const FEETECH_GRIPPER_BENIGN_OVERLOAD: u8 = 0x20;

#[inline]
pub fn is_position_inhibit_code(code: &str) -> bool {
    matches!(
        code,
        FEETECH_POSITION_INHIBITED_CODE
            | CODE_DISARM_REQUIRED
            | CODE_REST_REQUIRED
            | CODE_BLOCKING_STATUS
            | CODE_CALLER_NOT_AUTHORIZED
            | CODE_RECOVERY_UNCONFIRMED
    )
}

/// Exact gripper-only `0x20` (overload) is benign; any other bit or combined bit blocks.
#[inline]
pub fn is_blocking_live_status(joint: usize, status_bits: u8, gripper_index: Option<usize>) -> bool {
    status_bits != 0 && !(gripper_index == Some(joint) && status_bits == FEETECH_GRIPPER_BENIGN_OVERLOAD)
}

#[inline]
fn reg_to_enable_state(reg: TorqueReg) -> EnableState {
    match reg { TorqueReg::On => EnableState::Enabled, TorqueReg::Off => EnableState::Disabled, TorqueReg::Unknown => EnableState::Unknown }
}

fn joint_label(joint_names: &[String], joint: usize) -> HolderLabel {
    if let Some(name) = joint_names.get(joint).filter(|n| !n.is_empty()) {
        return HolderLabel::new(name);
    }
    let mut buf = [0u8; 8];
    let n = joint.saturating_add(1);
    buf[0] = b'J';
    let len = if n < 10 { buf[1] = b'0' + (n as u8); 2 } else if n < 100 { buf[1] = b'0' + ((n / 10) as u8); buf[2] = b'0' + ((n % 10) as u8); 3 } else { buf[1] = b'?'; 2 };
    HolderLabel::new(std::str::from_utf8(&buf[..len]).unwrap_or("J?"))
}

#[inline]
fn millis_u64(d: Duration) -> u64 { d.as_millis().min(u128::from(u64::MAX)) as u64 }

fn build_inhibit_record(rec: AxisPositionInhibit, now: Instant, joint_names: &[String]) -> PositionInhibitRecord {
    let joint = usize::from(rec.joint);
    PositionInhibitRecord {
        joint, joint_name: joint_label(joint_names, joint), motor_id: rec.motor_id, reason: rec.reason,
        latched_status_bits: rec.latched_status_bits, live_status_bits: rec.live_status_bits,
        last_attributable_torque: reg_to_enable_state(rec.last_attributable_torque),
        sample_age_ms: rec.last_torque_at.map(|at| millis_u64(now.saturating_duration_since(at))),
        sample_source: rec.sample_source, triggering_release: rec.triggering_release,
    }
}

fn build_isolated_record(rec: AxisIsolationState, now: Instant, joint_names: &[String], bus_loss_latched: bool) -> IsolatedAxisRecord {
    let joint = usize::from(rec.joint);
    IsolatedAxisRecord {
        joint, joint_name: joint_label(joint_names, joint), motor_id: rec.motor_id,
        consecutive_clean_misses: rec.consecutive_clean_misses,
        last_sample_age_ms: rec.last_sample_at.map(|at| millis_u64(now.saturating_duration_since(at))),
        bus_loss_latched,
    }
}

fn driver_disarmed_confirmed(drv: &dyn ArmDriver) -> bool {
    drv.is_hardware_disarmed_confirmed() && drv.enable_state() == EnableState::Disabled && !drv.has_any_joint_enabled() && !drv.has_known_partial_enable()
}

fn driver_rest_and_fresh(drv: &dyn ArmDriver, dof: usize) -> bool {
    drv.is_feedback_valid() && drv.feedback_all_within(dof, STOPPED_DISABLE_FEEDBACK_MAX_AGE) && drv.rest_pose_gate_status() == RestPoseGateStatus::Confirmed
}

fn driver_blocking_live_status_mask(drv: &dyn ArmDriver, dof: usize, gripper_index: Option<usize>) -> Option<u64> {
    let mut mask = 0u64;
    if let Some(ext) = drv.rt_ext() {
        let mut raw = [None; MAX_DOF];
        let count = ext.position_inhibits_into(&mut raw[..dof]);
        for rec in raw[..count.min(dof)].iter().flatten() {
            let j = usize::from(rec.joint);
            if j < 64 && is_blocking_live_status(j, rec.live_status_bits, gripper_index) { mask |= 1u64 << j; }
        }
    }
    let mut status = [0; MAX_DOF];
    if drv.rt_ext()?.position_status_into(&mut status[..dof]) < dof {
        return None;
    }
    for (j, &bits) in status[..dof].iter().enumerate() {
        if is_blocking_live_status(j, bits, gripper_index) { mask |= 1u64 << j; }
    }
    Some(mask)
}

/// Projects SAFE-HOLD sample inhibit, isolated-axis, and admission-metric records into `ArmObservation`.
pub(crate) fn populate_safe_hold_inhibit_fields(
    obs: &mut ArmObservation,
    sample: &SafeHoldSample,
    now: Instant,
    joint_names: &[String],
    gripper_index: Option<usize>,
) {
    obs.rt_admission_metrics = sample.admission_metrics.map(|m| GoalWriteOverrunMetrics {
        overrun_count: m.goal_write_overruns,
        admission_limit: m.goal_write_overrun_limit,
        max_observed_us: m.max_goal_acceptance_us,
    });
    let mut entries = Vec::new();
    let mut blocking_mask = 0u64;
    for rec in sample.inhibits[..sample.dof].iter().flatten() {
        let entry = build_inhibit_record(*rec, now, joint_names);
        if entry.joint < 64 && is_blocking_live_status(entry.joint, entry.live_status_bits, gripper_index) {
            blocking_mask |= 1u64 << entry.joint;
        }
        entries.push(entry);
    }
    obs.position_inhibits = (!entries.is_empty()).then(|| PositionInhibitsObservation {
        code: HolderLabel::new(FEETECH_POSITION_INHIBITED_CODE),
        entries,
        recovery_ready: false,
        blocking_live_status_mask: blocking_mask,
        not_ready_reason: None,
        settling_joint: None,
        off_rest_joint: None,
    });
    let isolated: Vec<_> = sample.isolated[..sample.dof]
        .iter()
        .flatten()
        .map(|rec| build_isolated_record(*rec, now, joint_names, sample.bus_loss))
        .collect();
    obs.isolated_axes = (!isolated.is_empty()).then_some(isolated);
}

/// Validates two distinct fresh attributable On samples per axis after the last affecting TX,
/// with clear live hardware status, before permitting inhibit latch clearing.
pub(crate) fn verify_driver_recovery_confirmation(drv: &dyn ArmDriver, dof: usize, gripper_index: Option<usize>) -> bool {
    let Some(ext) = drv.rt_ext() else { return false; };
    if !drv.is_feedback_valid() || drv.has_hardware_fault() || driver_blocking_live_status_mask(drv, dof, gripper_index) != Some(0) {
        return false;
    }
    let n = dof.min(MAX_DOF);
    let mut evidence = [TorqueEvidence::UNKNOWN; MAX_DOF];
    if ext.torque_evidence_into(&mut evidence[..n]) < n { return false; }
    let now = drv.clock_now();
    evidence[..n].iter().all(|ev| {
        ev.state == TorqueReg::On
            && ev.reads >= RECOVERY_REQUIRED_ON_READS
            && ev.request_seq > ev.last_torque_tx_seq
            && ev.at.is_some_and(|at| now.saturating_duration_since(at) <= RECOVERY_TORQUE_FRESH)
    })
}

impl SupervisorInner {
    /// Populates optional `position_inhibits`, `isolated_axes`, and `rt_admission_metrics` on `out`.
    pub(crate) fn fill_position_inhibit_observation(
        &self,
        out: &mut ArmObservation,
        mut spares: Option<&mut crate::rt_core::publish::AxisObservationSpares>,
    ) {
        fn recycle<T>(active: Option<Vec<T>>, spare: Option<&mut Vec<T>>) {
            if let (Some(mut active), Some(spare)) = (active, spare) {
                active.clear();
                debug_assert!(spare.is_empty() && spare.capacity() == 0);
                *spare = active;
            }
        }

        let clear_inhibits = |out: &mut ArmObservation, spares: Option<&mut crate::rt_core::publish::AxisObservationSpares>| {
            recycle(out.position_inhibits.take().map(|v| v.entries), spares.map(|s| &mut s.inhibits));
        };
        let clear_isolated = |out: &mut ArmObservation, spares: Option<&mut crate::rt_core::publish::AxisObservationSpares>| {
            recycle(out.isolated_axes.take(), spares.map(|s| &mut s.isolated));
        };
        let Some(drv) = self.read_driver_for_tick() else {
            clear_inhibits(out, spares.as_deref_mut());
            clear_isolated(out, spares);
            out.rt_admission_metrics = None;
            return;
        };
        let Some(ext) = drv.rt_ext() else {
            clear_inhibits(out, spares.as_deref_mut());
            clear_isolated(out, spares);
            out.rt_admission_metrics = None;
            return;
        };
        let (dof, now, gripper_idx) = (self.config.dof.min(MAX_DOF), drv.clock_now(), self.config.gripper_index());
        out.rt_admission_metrics = ext.rt_admission_metrics().map(|m| GoalWriteOverrunMetrics {
            overrun_count: m.goal_write_overruns, admission_limit: m.goal_write_overrun_limit, max_observed_us: m.max_goal_acceptance_us,
        });

        let mut raw_inhibits = [None; MAX_DOF];
        let count = ext.position_inhibits_into(&mut raw_inhibits[..dof]);
        if count == 0 {
            clear_inhibits(out, spares.as_deref_mut());
        } else {
            let live_status = driver_blocking_live_status_mask(&*drv, dof, gripper_idx);
            let mut blocking_mask = live_status.unwrap_or(0);
            let slot = out.position_inhibits.get_or_insert_with(|| {
                let mut slot = PositionInhibitsObservation::empty();
                if let Some(spares) = spares.as_deref_mut() {
                    slot.entries = std::mem::take(&mut spares.inhibits);
                }
                slot
            });
            slot.code = HolderLabel::new(FEETECH_POSITION_INHIBITED_CODE);
            slot.entries.clear();
            for rec in raw_inhibits[..count.min(dof)].iter().flatten() {
                let entry = build_inhibit_record(*rec, now, &self.config.joint_names);
                if entry.joint < 64 && is_blocking_live_status(entry.joint, entry.live_status_bits, gripper_idx) {
                    blocking_mask |= 1u64 << entry.joint;
                }
                slot.entries.push(entry);
            }
            slot.blocking_live_status_mask = blocking_mask;
            let (reason, settling_joint, off_rest_joint) = self.recovery_not_ready_reason(&*drv, dof, live_status, blocking_mask);
            slot.recovery_ready = reason.is_none();
            slot.not_ready_reason = reason;
            slot.settling_joint = settling_joint;
            slot.off_rest_joint = off_rest_joint;
        }

        let mut raw_isolated = [None; MAX_DOF];
        let iso_count = ext.isolated_axes_into(&mut raw_isolated[..dof]);
        if iso_count == 0 {
            clear_isolated(out, spares);
        } else {
            let bus_loss_latched = matches!(self.safety.state(), SafetyState::Fault(FaultReason::BusLoss))
                || self.safety.fault().is_some_and(|f| f.code == FaultCode::BusLoss);
            let slot = out.isolated_axes.get_or_insert_with(|| {
                spares.map_or_else(Vec::new, |spares| std::mem::take(&mut spares.isolated))
            });
            slot.clear();
            for rec in raw_isolated[..iso_count.min(dof)].iter().flatten() {
                slot.push(build_isolated_record(*rec, now, &self.config.joint_names, bus_loss_latched));
            }
        }
    }

    /// First unmet recovery prerequisite (None = ready) and, for `Settling`, the first arm joint above its rest-pose
    /// velocity limit. Same conjunction as the recovery gate's preconditions; the gate still re-checks at egress.
    fn recovery_not_ready_reason(
        &self, drv: &dyn ArmDriver, dof: usize, live_status: Option<u64>, blocking_mask: u64,
    ) -> (Option<RecoveryNotReadyReason>, Option<usize>, Option<usize>) {
        let disarmed = !self.is_torqued && self.torque_intent == TorqueIntent::Off && driver_disarmed_confirmed(drv);
        let reason = if !disarmed {
            RecoveryNotReadyReason::NotDisarmed
        } else if self.estop_pending() || self.safety.state().is_stopped() {
            RecoveryNotReadyReason::Stopped
        } else if self.active_trajectory.is_some() || self.servo_target.is_some() || self.torque_transition.is_some() || self.disable_pending {
            RecoveryNotReadyReason::Busy
        } else if live_status != Some(0) || blocking_mask != 0 || drv.has_hardware_fault() {
            RecoveryNotReadyReason::Status
        } else if !drv.is_feedback_valid() || !drv.feedback_all_within(dof, STOPPED_DISABLE_FEEDBACK_MAX_AGE) {
            RecoveryNotReadyReason::FeedbackStale
        } else {
            match drv.rest_pose_gate_status() {
                RestPoseGateStatus::Confirmed => return (None, None, None),
                RestPoseGateStatus::PendingDrainOrWindow => RecoveryNotReadyReason::EvidencePending,
                RestPoseGateStatus::StaleOrMissing => RecoveryNotReadyReason::FeedbackStale,
                RestPoseGateStatus::RefusedNonRest => {
                    use RestEnvelopeViolation::*;
                    let joint = match drv.rest_pose_gate_violation() {
                        Some(JointMoving { joint, .. }) => {
                            return (Some(RecoveryNotReadyReason::Settling), Some(joint), None);
                        }
                        Some(JointOutsideTolerance { joint, .. }
                            | SupportTorqueExceeded { joint, .. }
                            | SupportLoadExceeded { joint, .. }) => Some(joint),
                        _ => None,
                    };
                    return (Some(RecoveryNotReadyReason::OffRest), None, joint);
                }
            }
        };
        (Some(reason), None, None)
    }

    /// Evaluates the Feetech RT position-inhibit recovery gate BEFORE reducer install or preseed.
    pub(crate) fn check_position_inhibit_recovery_gate(&self, origin: EnableOrigin) -> Result<u64, &'static str> {
        let Some(drv) = self.read_driver_for_tick() else {
            return if self.driver.is_some() && self.capture_driver_cache.supports_position_inhibits {
                Err("DRIVER_BUSY")
            } else {
                Ok(0)
            };
        };
        let mask = drv.rt_ext().map_or(0, |ext| ext.position_inhibit_mask());
        if mask == 0 { return Ok(0); }
        if !matches!(origin, EnableOrigin::BrokerTransition | EnableOrigin::LegacyWs { .. }) {
            return Err(CODE_CALLER_NOT_AUTHORIZED);
        }
        if self.is_torqued || self.torque_intent == TorqueIntent::On || !driver_disarmed_confirmed(&*drv) {
            return Err(CODE_DISARM_REQUIRED);
        }
        if self.active_trajectory.is_some() || self.servo_target.is_some() || self.torque_transition.is_some() || self.disable_pending {
            return Err("MOTION_BUSY");
        }
        if self.estop_pending() || self.safety.state().is_stopped() {
            return Err(if matches!(self.safety.state(), SafetyState::Fault(_)) { "FAULT_ACTIVE" } else { "ESTOP_ACTIVE" });
        }
        self.revalidate_recovery_at_preseed_egress(&*drv, mask)?;
        Ok(mask)
    }

    /// Revalidates recovery prerequisites at preseed egress right before `begin_torque`.
    pub(crate) fn revalidate_recovery_at_preseed_egress(&self, drv: &dyn ArmDriver, recovery_inhibit_mask: u64) -> Result<(), &'static str> {
        if recovery_inhibit_mask == 0 { return Ok(()); }
        if !driver_disarmed_confirmed(drv) { return Err(CODE_DISARM_REQUIRED); }
        let dof = self.config.dof.min(MAX_DOF);
        if !driver_rest_and_fresh(drv, dof) { return Err(CODE_REST_REQUIRED); }
        let blocking_mask = driver_blocking_live_status_mask(drv, dof, self.config.gripper_index())
            .ok_or("DRIVER_BUSY")?;
        if drv.has_hardware_fault() || blocking_mask != 0 {
            return Err(CODE_BLOCKING_STATUS);
        }
        let ext = drv.rt_ext().ok_or("DRIVER_BUSY")?;
        if ext.position_inhibit_mask() != recovery_inhibit_mask {
            return Err("DRIVER_BUSY");
        }
        ext.check_recovery_preseed_egress()
    }

    /// Commits recovery inhibit clearing at the final Armed boundary after 2-read confirmation.
    pub(crate) fn commit_recovery_inhibit_clear(&mut self, expected_mask: u64, nonblocking: bool) -> Result<(), &'static str> {
        if expected_mask == 0 { return Ok(()); }
        let (dof, gripper_idx) = (self.config.dof.min(MAX_DOF), self.config.gripper_index());
        let Some(mut d) = self.driver.take() else { return Err(CODE_RECOVERY_UNCONFIRMED); };
        let run = |drv: &mut dyn ArmDriver| -> bool {
            verify_driver_recovery_confirmation(&*drv, dof, gripper_idx)
                && drv.rt_ext_mut().is_some_and(|ext| ext.confirm_recovery_clear_inhibits(expected_mask))
        };
        let cleared = if nonblocking { d.try_with_mut(run).unwrap_or(false) } else { d.with_mut(run).unwrap_or(false) };
        self.driver = Some(d);
        if cleared { Ok(()) } else { Err(CODE_RECOVERY_UNCONFIRMED) }
    }
}

/// Builds a wire-compatible `409 Conflict` `ApiError` with structured `FEETECH_POSITION_INHIBITED` details.
pub fn build_position_inhibit_api_error(
    code: &'static str,
    obs_inhibits: Option<&PositionInhibitsObservation>,
    safety_state_hint: Option<&SafetyState>,
) -> ApiError {
    build_position_inhibit_api_error_inner(code, obs_inhibits, safety_state_hint, &[])
}

pub(crate) fn build_observed_position_inhibit_api_error(
    code: &'static str,
    obs: Option<&ArmObservation>,
    config: Option<&crate::model::ArmConfig>,
    safety_state_hint: Option<&SafetyState>,
) -> ApiError {
    #[cfg(not(target_arch = "wasm32"))]
    let missing_blockers = {
        let mut details = Vec::new();
        let source = obs.zip(config).and_then(|(obs, config)| {
            Some((obs, config, obs.position_inhibits.as_ref()?, config.feetech.as_ref()?))
        });
        if let Some((obs, config, inhibits, feetech)) = source {
            for (joint, calib) in feetech.joints.iter().take(MAX_DOF).enumerate() {
                if inhibits.blocking_live_status_mask & (1 << joint) == 0 {
                    continue;
                }
                let live_error = obs.motor_errors.get(joint).and_then(Option::as_ref)
                    .filter(|error| is_blocking_live_status(joint, error.code, config.gripper_index()));
                if let Some(error) = live_error {
                    details.push(BlockingLiveJointDetail {
                        joint,
                        joint_name: joint_label(&config.joint_names, joint),
                        motor_id: u16::from(calib.id),
                        live_status_bits: error.code,
                    });
                }
            }
        }
        details
    };
    #[cfg(target_arch = "wasm32")]
    let missing_blockers: [BlockingLiveJointDetail; 0] = {
        let _ = config;
        []
    };
    build_position_inhibit_api_error_inner(
        code, obs.and_then(|o| o.position_inhibits.as_ref()), safety_state_hint, &missing_blockers,
    )
}

fn build_position_inhibit_api_error_inner(
    code: &'static str,
    obs_inhibits: Option<&PositionInhibitsObservation>,
    safety_state_hint: Option<&SafetyState>,
    missing_blockers: &[BlockingLiveJointDetail],
) -> ApiError {
    let refusal_kind = match code {
        CODE_REST_REQUIRED => PositionInhibitRefusalKind::RestRequired,
        CODE_BLOCKING_STATUS => PositionInhibitRefusalKind::BlockingLiveStatus,
        CODE_CALLER_NOT_AUTHORIZED => PositionInhibitRefusalKind::CallerNotAuthorized,
        CODE_RECOVERY_UNCONFIRMED => PositionInhibitRefusalKind::RecoveryUnconfirmed,
        _ => PositionInhibitRefusalKind::DisarmAndRestRequired,
    };
    let inhibits = obs_inhibits.map_or_else(Vec::new, |o| o.entries.clone());
    let joints: Vec<HolderLabel> = inhibits.iter().map(|e| e.joint_name).collect();
    let blocking_mask = obs_inhibits.map_or(0, |o| o.blocking_live_status_mask);
    let mut blocking_live_joints: Vec<BlockingLiveJointDetail> = inhibits
        .iter()
        .filter(|e| {
            e.live_status_bits != 0
                && e.joint < 64
                && (blocking_mask & (1u64 << e.joint)) != 0
                && !missing_blockers.iter().any(|detail| detail.joint == e.joint)
        })
        .map(|e| BlockingLiveJointDetail { joint: e.joint, joint_name: e.joint_name, motor_id: e.motor_id, live_status_bits: e.live_status_bits })
        .collect();
    blocking_live_joints.extend_from_slice(missing_blockers);
    let live_clear = blocking_mask == 0;
    let prerequisites = match refusal_kind {
        PositionInhibitRefusalKind::RestRequired => RecoveryPrerequisites { disarmed_confirmed: true, at_verified_rest: false, live_status_clear: live_clear },
        PositionInhibitRefusalKind::BlockingLiveStatus => RecoveryPrerequisites { disarmed_confirmed: true, at_verified_rest: true, live_status_clear: false },
        _ => RecoveryPrerequisites { disarmed_confirmed: false, at_verified_rest: false, live_status_clear: live_clear },
    };
    let joint_list = if joints.is_empty() { "inhibited joints".into() } else { joints.iter().map(HolderLabel::as_str).collect::<Vec<_>>().join(", ") };
    let message = match refusal_kind {
        PositionInhibitRefusalKind::DisarmAndRestRequired => format!("Position commands paused for {joint_list}. Confirm whole-arm torque off at rest before recovery Enable, or start on-site recovery."),
        PositionInhibitRefusalKind::RestRequired => format!("Position commands paused for {joint_list}. Fresh verified rest-pose evidence is required before recovery Enable, or start on-site recovery."),
        PositionInhibitRefusalKind::BlockingLiveStatus => {
            if blocking_live_joints.is_empty() {
                "The arm still reports a blocking motor fault. Start on-site recovery.".into()
            } else {
                let blockers = blocking_live_joints.iter().map(|joint| joint.joint_name.as_str()).collect::<Vec<_>>().join(", ");
                format!("{blockers} still reports a blocking motor fault. Start on-site recovery.")
            }
        }
        PositionInhibitRefusalKind::CallerNotAuthorized => format!("Position commands paused for {joint_list}. Explicit leased operator recovery Enable is required."),
        PositionInhibitRefusalKind::RecoveryUnconfirmed => format!("Recovery Enable did not confirm two fresh torque-on samples with clear status for {joint_list}; position inhibit latch preserved."),
    };
    let details = PositionInhibitRefusalDetails {
        refusal_kind, on_site_recovery: true, recovery_action: HolderLabel::new("leased_ws_enable"),
        joints, inhibits, blocking_live_joints, prerequisites,
    };
    ApiError {
        status: StatusCode::CONFLICT, error: FEETECH_POSITION_INHIBITED_CODE.into(), message,
        code: Some(FEETECH_POSITION_INHIBITED_CODE.into()), safety_state: safety_state_hint.map(|s| format!("{s:?}")),
        details: serde_json::to_value(details).ok().map(Box::new), workspace_violation: None, current_revision: None, retry_after_s: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::{Transport, TransportError};

    struct NoIoBoundedTransport;

    impl Transport for NoIoBoundedTransport {
        fn supports_bounded_io(&self) -> bool { true }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
            panic!("the inhibit gate must not read the wire")
        }
        fn write(&mut self, _: &[u8]) -> Result<usize, TransportError> {
            panic!("the inhibit gate must not write the wire")
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            panic!("the inhibit gate must not flush the wire")
        }
    }

    #[test]
    fn recovery_gate_refuses_contended_driver_and_requires_fresh_attempt() {
        let config = crate::model::ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
        let driver = Box::new(crate::driver::FeetechArmDriver::new(
            NoIoBoundedTransport, vec![1, 2, 3, 4, 5, 6],
        ));
        let wrapped = crate::driver::zero_offset::ZeroOffsetDriver::new(driver, &[0.0; 6]);
        let mut inner = SupervisorInner::new(config).with_driver(Box::new(wrapped));
        inner.nonblocking_driver_release = true;
        inner.with_contended_driver_for_test(|inner| {
            assert_eq!(inner.check_position_inhibit_recovery_gate(EnableOrigin::BrokerTransition), Err("DRIVER_BUSY"));
        });
        assert_eq!(inner.check_position_inhibit_recovery_gate(EnableOrigin::BrokerTransition), Ok(0));
    }

    #[test]
    fn contended_legacy_damiao_passes_position_inhibit_enable_gate() {
        let config = crate::model::ArmConfig::rebot_dm();
        let driver = crate::driver::DamiaoArmDriver::new(
            crate::transport::MockCanTransport::new(),
            (1..=config.dof as u16).collect(),
            config.expected_timeout_counts.clone().unwrap(),
        ).unwrap();
        let mut inner = SupervisorInner::new(config).with_driver(Box::new(driver));
        assert!(inner.driver.as_ref().unwrap().is_legacy());
        inner.nonblocking_driver_release = true;
        inner.with_contended_driver_for_test(|inner| {
            assert!(inner.read_driver_for_tick().is_none());
            assert_eq!(
                inner.check_position_inhibit_recovery_gate(EnableOrigin::BrokerTransition),
                Ok(0)
            );
        });
    }
}
