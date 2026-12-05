//! RobStride profile configuration, model-specific fault decoding, voltage/parameter readback,
//! and advisory mode-status / reset diagnostics.
//!
//! Qualification status remains `doc_based_unqualified`: Type-2 mode status and Type-17/Type-21
//! telemetry are diagnostic only and never claim hardware torque confirmation.

use std::time::{Duration, Instant};

use super::*;
use crate::driver::rt_contract::{AxisProbe, TorqueReg};
use crate::motor_mode::ControlMode;
use crate::protocol::robstride::{
    self, RobStrideConfigError, RobStrideDeviceIdentity, RobStrideDriverConfig, RobStrideLimits,
    RobStrideModeStatus, RobStrideModel, RobStrideParamReply, RobStrideWatchdogConfig,
    ValidatedRobStrideConfig,
};

impl<C: CanTransport> RobStrideArmDriver<C> {
    /// Construct a driver from a validated profile configuration (configured motor IDs, host ID,
    /// per-axis models, supported modes, per-axis limits, and voltage/watchdog settings).
    pub fn from_config(can: C, config: RobStrideDriverConfig) -> Result<Self, RobStrideConfigError> {
        let validated = config.validate()?;
        Ok(Self::from_validated_config(can, validated))
    }

    /// Construct a driver from an already-validated [`ValidatedRobStrideConfig`].
    pub fn from_validated_config(can: C, config: ValidatedRobStrideConfig) -> Self {
        let dof = config.joints.len();
        let clock = can.clock();
        let motor_ids = config.joints.iter().map(|j| j.motor_id).collect();
        let models = config.joints.iter().map(|j| j.model).collect();
        let control_modes = config.joints.iter().map(|j| j.control_mode).collect();
        let limits = config.joints.iter().map(|j| j.limits).collect();
        let voltage_param_index = config.joints.iter().map(|j| j.voltage_param_index).collect();

        Self {
            can,
            motor_ids,
            master_id: config.host_id,
            models,
            control_modes,
            limits,
            voltage_param_index,
            watchdog: config.watchdog,
            default_kp: config.default_kp,
            default_kd: config.default_kd,
            cached_states: vec![JointState::default(); dof],
            last_feedback_instant: vec![None; dof],
            pose_feedback_instant: vec![None; dof],
            feedback_seq: vec![0; dof],
            feedback_continuity_epoch: vec![0; dof],
            rx_empty_instant: None,
            feedback_queue_bound: vec![None; dof],
            rest_pose_boundary: vec![None; dof],
            control_release_id: 0,
            control_release_managed: false,
            rest_pose_window: vec![CausalWindow::default(); dof],
            whole_arm_rest_window: WholeArmRestWindow::default(),
            motor_zero_scalar_disable: false,
            last_read_drained: false,
            awaiting_rx_boundary: false,
            fault_flags: vec![0; dof],
            detailed_fault_bits: vec![0; dof],
            detailed_warning_bits: vec![0; dof],
            last_mode_status: vec![None; dof],
            reset_detected_mask: 0,
            bus_voltage_v: vec![None; dof],
            bus_voltage_instant: vec![None; dof],
            last_param_reply: vec![None; dof],
            last_device_identity: vec![None; dof],
            clock,
            abort_flag: None,
            estop_gate: None,
            stopped_disable_gate: None,
            rest_envelope: None,
            tx_release_deadline: None,
            disable_dispatched_mask: 0,
            missing_rx_stamp_history: [(0, None, 0); ROBSTRIDE_MISSING_RX_HISTORY_CAP],
            missing_rx_stamp_seq: 0,
            #[cfg(not(target_arch = "wasm32"))]
            rx_reject_history: [None; ROBSTRIDE_MISSING_RX_HISTORY_CAP],
            #[cfg(not(target_arch = "wasm32"))]
            rx_reject_seq: 0,
            rt: rt::ReleaseState::new(dof),
            #[cfg(not(target_arch = "wasm32"))]
            shadow_staging: crate::torque::shadow::ShadowDriverStaging::new(false),
        }
    }

    pub fn motor_ids(&self) -> &[u8] {
        &self.motor_ids
    }

    pub fn host_id(&self) -> u8 {
        self.master_id
    }

    pub fn axis_model(&self, axis: usize) -> Option<RobStrideModel> {
        self.models.get(axis).copied()
    }

    pub fn axis_limits(&self, axis: usize) -> Option<RobStrideLimits> {
        self.limits.get(axis).copied()
    }

    /// Control modes supported for `axis` according to its configured [`RobStrideModel`].
    pub fn supported_modes(&self, axis: usize) -> &'static [ControlMode] {
        self.models
            .get(axis)
            .map_or(&[], |m| m.supported_control_modes())
    }

    pub fn active_mode(&self, axis: usize) -> Option<ControlMode> {
        self.control_modes.get(axis).copied()
    }

    /// Fail-closed check verifying that `mode` is supported by `axis`'s configured model.
    pub fn validate_mode_request(
        &self,
        axis: usize,
        mode: ControlMode,
    ) -> Result<(), ArmDriverError> {
        let Some(model) = self.models.get(axis).copied() else {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: axis + 1,
            });
        };
        if !model.supports_control_mode(mode) {
            return Err(ArmDriverError::Protocol(format!(
                "RobStride joint {axis} ({}) does not support control mode '{mode}'",
                model.name()
            )));
        }
        Ok(())
    }

    /// Advisory Type-2 mode status (`Reset`/`Calibration`/`Motor`) last observed on `axis`.
    /// Never used to claim causal hardware torque confirmation while `doc_based_unqualified`.
    pub fn axis_mode_status(&self, axis: usize) -> Option<RobStrideModeStatus> {
        self.last_mode_status.get(axis).copied().flatten()
    }

    /// Advisory bitmask of axes observed transitioning `Motor -> Reset` (e.g. brownout/power-cycle).
    pub fn reset_detected_mask(&self) -> u64 {
        self.reset_detected_mask
    }

    pub fn clear_reset_detected(&mut self) {
        self.reset_detected_mask = 0;
    }

    pub fn detailed_fault_bits(&self) -> &[u32] {
        &self.detailed_fault_bits
    }

    pub fn detailed_warning_bits(&self) -> &[u32] {
        &self.detailed_warning_bits
    }

    pub fn watchdog_config(&self) -> Option<&RobStrideWatchdogConfig> {
        self.watchdog.as_ref()
    }

    pub fn supports_voltage(&self, axis: usize) -> bool {
        self.voltage_param_index
            .get(axis)
            .copied()
            .flatten()
            .is_some()
    }

    pub fn any_supports_voltage(&self) -> bool {
        self.voltage_param_index.iter().any(Option::is_some)
    }

    pub fn bus_voltages(&self) -> Vec<Option<f32>> {
        self.bus_voltage_v.clone()
    }

    pub fn bus_voltages_into(&self, out: &mut [Option<f32>]) -> usize {
        let n = out.len().min(self.bus_voltage_v.len());
        out[..n].copy_from_slice(&self.bus_voltage_v[..n]);
        n
    }

    pub fn fresh_bus_voltage(&self, axis: usize, max_age: Duration) -> Option<f32> {
        let at = self.bus_voltage_instant.get(axis).copied().flatten()?;
        if self.since(at) > max_age {
            return None;
        }
        self.bus_voltage_v.get(axis).copied().flatten()
    }

    /// Transmit a single Type-17 `VBUS` read request for `axis` if voltage readback is supported.
    /// Returns `Ok(false)` with zero bus TX when the axis/model does not support voltage reads.
    pub fn request_bus_voltage(&mut self, axis: usize) -> Result<bool, ArmDriverError> {
        let Some(&motor_id) = self.motor_ids.get(axis) else {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: axis + 1,
            });
        };
        let Some(param_index) = self.voltage_param_index[axis] else {
            return Ok(false);
        };
        if self.tx_release_deadline.is_some_and(|dl| self.now() >= dl) {
            return Err(TransportError::Timeout.into());
        }
        let frame = robstride::build_param_read_frame(motor_id, self.master_id, param_index);
        self.can.transmit(&frame)?;
        if !self.rt_active() {
            self.can.flush()?;
        }
        Ok(true)
    }

    /// Bounded read-only Type-17 parameter query with causal timestamp correlation (`rx_at >= tx_at`).
    pub fn poll_param_read(
        &mut self,
        axis: usize,
        param_index: u16,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<RobStrideParamReply>, ArmDriverError> {
        if self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic(
                "RobStride param read is not permitted during an active RT release",
            ));
        }
        self.poll_param_read_inner(axis, param_index, deadline, max_rx)
    }

    fn poll_param_read_inner(
        &mut self,
        axis: usize,
        param_index: u16,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<RobStrideParamReply>, ArmDriverError> {
        let Some(&motor_id) = self.motor_ids.get(axis) else {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: axis + 1,
            });
        };
        if self.now() >= deadline {
            return Ok(None);
        }
        self.last_param_reply[axis] = None;
        let frame = robstride::build_param_read_frame(motor_id, self.master_id, param_index);
        let tx_at = self.now();
        if !self.scan_transmit(&frame, deadline)? {
            return Ok(None);
        }

        self.await_bounded_reply(deadline, max_rx, |drv| {
            drv.last_param_reply[axis].and_then(|(reply, rx_at)| {
                (reply.motor_id == motor_id
                    && reply.host_id == drv.master_id
                    && reply.index == param_index
                    && rx_at >= tx_at)
                    .then_some(reply)
            })
        })
    }

    /// Bounded read-only bus-voltage query for `axis`. Returns `Ok(None)` with 0 TX when
    /// voltage readback is unsupported on `axis`.
    pub fn poll_bus_voltage(
        &mut self,
        axis: usize,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<f32>, ArmDriverError> {
        let Some(param_index) = self.voltage_param_index.get(axis).copied().flatten() else {
            return Ok(None);
        };
        let Some(reply) = self.poll_param_read(axis, param_index, deadline, max_rx)? else {
            return Ok(None);
        };
        if !reply.is_ok() {
            return Ok(None);
        }
        let volts = reply.as_f32();
        Ok((volts.is_finite() && volts >= 0.0).then_some(volts))
    }

    fn poll_bus_voltage_scan(
        &mut self,
        axis: usize,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<f32>, ArmDriverError> {
        let Some(param_index) = self.voltage_param_index.get(axis).copied().flatten() else {
            return Ok(None);
        };
        let Some(reply) = self.poll_param_read_inner(axis, param_index, deadline, max_rx)? else {
            return Ok(None);
        };
        if !reply.is_ok() {
            return Ok(None);
        }
        let volts = reply.as_f32();
        Ok((volts.is_finite() && volts >= 0.0).then_some(volts))
    }

    /// Bounded read-only watchdog parameter readback when `watchdog.param_index` is configured.
    /// Never writes parameters; startup watchdog restore stays disabled until hardware verification.
    pub fn read_watchdog_param(
        &mut self,
        axis: usize,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<RobStrideParamReply>, ArmDriverError> {
        let Some(param_index) = self.watchdog.as_ref().and_then(|w| w.param_index) else {
            return Ok(None);
        };
        self.poll_param_read(axis, param_index, deadline, max_rx)
    }

    /// Bounded read-only Type-0 device-ID query for `axis`.
    pub fn probe_device_id(
        &mut self,
        axis: usize,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<RobStrideDeviceIdentity>, ArmDriverError> {
        if self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic(
                "RobStride device-ID probe is not permitted during an active RT release",
            ));
        }
        match self.probe_device_id_scan(axis, deadline, max_rx)? {
            ScanProbeOutcome::Replied(id) => Ok(Some(id)),
            ScanProbeOutcome::NoReply
            | ScanProbeOutcome::TxBudgetOrDeadline
            | ScanProbeOutcome::DuplicateReply => Ok(None),
        }
    }

    fn probe_device_id_scan(
        &mut self,
        axis: usize,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<ScanProbeOutcome, ArmDriverError> {
        let Some(&motor_id) = self.motor_ids.get(axis) else {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.motor_ids.len(),
                actual: axis + 1,
            });
        };
        if self.now() >= deadline {
            return Ok(ScanProbeOutcome::TxBudgetOrDeadline);
        }
        self.last_device_identity[axis] = None;
        let prior_count = self.rt.type0_rx_counts.get(axis).copied().unwrap_or(0);
        let frame = robstride::build_get_device_id_frame(motor_id, self.master_id);
        let tx_at = self.now();
        if !self.scan_transmit(&frame, deadline)? {
            return Ok(ScanProbeOutcome::TxBudgetOrDeadline);
        }

        let found = self.await_bounded_reply(deadline, max_rx, |drv| {
            drv.last_device_identity[axis].and_then(|(identity, rx_at)| {
                (identity.motor_id == motor_id && rx_at >= tx_at).then_some(identity)
            })
        })?;
        if let Some(id) = found {
            if self.rt.type0_rx_counts.get(axis).copied().unwrap_or(0)
                > prior_count.saturating_add(1)
            {
                return Ok(ScanProbeOutcome::DuplicateReply);
            }
            // Brief post-match quiet drain to catch delayed or second-frame duplicate Type-0 replies.
            let left = deadline.saturating_duration_since(self.now());
            let quiet = left.min(Duration::from_millis(1));
            if !quiet.is_zero() {
                if let Some(clock) = &self.clock {
                    clock.sleep(quiet);
                } else {
                    std::thread::sleep(quiet);
                }
            }
            let rx_cap = match self.rt.io {
                Some(io) => usize::from(io.rx_remaining.saturating_sub(self.rt.used.rx)).min(8),
                None => 8,
            };
            if rx_cap > 0 && self.now() < deadline {
                let span = deadline
                    .saturating_duration_since(self.now())
                    .min(Duration::from_millis(1))
                    .max(Duration::from_micros(1));
                #[cfg(target_os = "linux")]
                let (processed, drained, hit_err) = if self.rt.io.is_some() {
                    crate::transport::socketcan::with_bounded_receive(|| {
                        self.drain_rx_bounded(rx_cap, Some(deadline), span)
                    })
                } else {
                    self.drain_rx_bounded(rx_cap, Some(deadline), span)
                };
                #[cfg(not(target_os = "linux"))]
                let (processed, drained, hit_err) =
                    self.drain_rx_bounded(rx_cap, Some(deadline), span);
                if self.rt.io.is_some() {
                    self.rt.used.rx = self.rt.used.rx.saturating_add(processed);
                    self.rt.used.rx_drained = drained;
                }
                if hit_err {
                    return Err(ArmDriverError::ProtocolStatic("CAN_RX_ERROR"));
                }
            }
            if self.rt.type0_rx_counts.get(axis).copied().unwrap_or(0)
                > prior_count.saturating_add(1)
            {
                return Ok(ScanProbeOutcome::DuplicateReply);
            }
            Ok(ScanProbeOutcome::Replied(id))
        } else {
            Ok(ScanProbeOutcome::NoReply)
        }
    }

    fn scan_transmit(&mut self, frame: &CanFrame, deadline: Instant) -> Result<bool, ArmDriverError> {
        if let Some(io) = self.rt.io {
            if self.rt.used.tx.saturating_sub(self.rt.protective_attempts) >= io.tx_remaining
                || self.now() >= deadline.min(io.tx_cutoff)
            {
                return Ok(false);
            }
            self.rt.used.tx = self.rt.used.tx.saturating_add(1);
            match self.can.transmit(frame) {
                Ok(()) => {
                    if !self.can.flush_is_noop() && self.now() < deadline.min(io.tx_cutoff) {
                        self.can
                            .flush()
                            .map_err(|_| ArmDriverError::ProtocolStatic("CAN_TX_ERROR"))?;
                    }
                    Ok(true)
                }
                Err(TransportError::WouldBlock | TransportError::NoBufferSpace) => Ok(false),
                Err(_) => Err(ArmDriverError::ProtocolStatic("CAN_TX_ERROR")),
            }
        } else {
            if self.now() >= deadline {
                return Ok(false);
            }
            self.can
                .transmit(frame)
                .map_err(|_| ArmDriverError::ProtocolStatic("CAN_TX_ERROR"))?;
            if !self.can.flush_is_noop() {
                self.can
                    .flush()
                    .map_err(|_| ArmDriverError::ProtocolStatic("CAN_TX_ERROR"))?;
            }
            Ok(true)
        }
    }

    fn await_bounded_reply<T>(
        &mut self,
        deadline: Instant,
        max_rx: u16,
        mut matched: impl FnMut(&Self) -> Option<T>,
    ) -> Result<Option<T>, ArmDriverError> {
        const POLL_STEP: Duration = Duration::from_millis(1);
        let mut remaining_rx = usize::from(max_rx);
        while remaining_rx > 0 && self.now() < deadline {
            let rx_cap = if let Some(io) = self.rt.io {
                remaining_rx.min(usize::from(io.rx_remaining.saturating_sub(self.rt.used.rx)))
            } else {
                remaining_rx
            };
            if rx_cap == 0 {
                break;
            }
            let span = deadline.saturating_duration_since(self.now());
            #[cfg(target_os = "linux")]
            let (processed, drained, hit_err) = if self.rt.io.is_some() {
                crate::transport::socketcan::with_bounded_receive(|| {
                    self.drain_rx_bounded(rx_cap, Some(deadline), span.max(Duration::from_micros(1)))
                })
            } else {
                self.drain_rx_bounded(rx_cap, Some(deadline), span.max(Duration::from_micros(1)))
            };
            #[cfg(not(target_os = "linux"))]
            let (processed, drained, hit_err) =
                self.drain_rx_bounded(rx_cap, Some(deadline), span.max(Duration::from_micros(1)));
            if self.rt.io.is_some() {
                self.rt.used.rx = self.rt.used.rx.saturating_add(processed);
                self.rt.used.rx_drained = drained;
            }
            remaining_rx = remaining_rx.saturating_sub(usize::from(processed));
            if hit_err {
                return Err(ArmDriverError::ProtocolStatic("CAN_RX_ERROR"));
            }
            if let Some(found) = matched(self) {
                return Ok(Some(found));
            }
            if remaining_rx == 0 || (!drained && processed == 0) || self.now() >= deadline {
                break;
            }
            if drained {
                let left = deadline.saturating_duration_since(self.now());
                let step = POLL_STEP.min(left);
                if step.is_zero() {
                    break;
                }
                if let Some(clock) = &self.clock {
                    clock.sleep(step);
                } else {
                    std::thread::sleep(step);
                }
            }
        }
        Ok(matched(self))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ScanProbeOutcome {
    Replied(RobStrideDeviceIdentity),
    DuplicateReply,
    NoReply,
    TxBudgetOrDeadline,
}

impl<C: CanTransport> CommissioningExt for RobStrideArmDriver<C> {
    fn scan_motor_identities(&mut self, deadline: Instant) -> Result<MotorScanSnapshot, &'static str> {
        if self.is_enabled() || self.has_any_joint_enabled() || self.torque_transition_pending() {
            return Err("MOTOR_SCAN_ARMED");
        }
        let dof = self.motor_ids.len().min(crate::rt_core::mailbox::MAX_DOF);
        let effective_deadline = match self.rt.io {
            Some(io) => deadline.min(io.tx_cutoff),
            None => deadline,
        };
        let mut snapshot = MotorScanSnapshot::new(
            MotorScanVendor::RobStride,
            MotorScanKind::RobStrideType0,
            dof,
            true,
            false,
            Some("WATCHDOG_RESTORE_UNVERIFIED"),
            Some("RobStride startup watchdog restore is disabled until hardware verification is complete (doc_based_unqualified)."),
        );

        const MAX_AXIS_PROBE: Duration = Duration::from_millis(25);
        const MAX_AXIS_VBUS: Duration = Duration::from_millis(15);

        let abort_scan_io = |motor_ids: &[u8],
                             models: &[robstride::RobStrideModel],
                             snapshot: &mut MotorScanSnapshot,
                             start_axis: usize,
                             dof: usize,
                             is_tx: bool| {
            if is_tx {
                snapshot.aborted_on_tx_error = true;
            } else {
                snapshot.aborted_on_rx_error = true;
            }
            let err_tag = if is_tx { "tx_error" } else { "transport_error" };
            for rem in start_axis..dof {
                let rem_slot = &mut snapshot.joints[rem];
                rem_slot.motor_id = Some(u16::from(motor_ids[rem]));
                rem_slot.model_name = Some(models[rem].name());
                rem_slot.torque_state = MotorScanTorqueState::Unknown;
                rem_slot.responded = false;
                rem_slot.error = Some(err_tag);
            }
        };

        // Pre-scan non-blocking RX check: hard CAN RX error aborts immediately with 0 TX.
        let pre_rx_cap = match self.rt.io {
            Some(io) => usize::from(io.rx_remaining.saturating_sub(self.rt.used.rx)).min(16),
            None => 16,
        };
        if pre_rx_cap > 0 && self.now() < effective_deadline {
            let pre_span = effective_deadline
                .saturating_duration_since(self.now())
                .min(Duration::from_millis(2))
                .max(Duration::from_micros(1));
            #[cfg(target_os = "linux")]
            let (processed, drained, hit_err) = if self.rt.io.is_some() {
                crate::transport::socketcan::with_bounded_receive(|| {
                    self.drain_rx_bounded(pre_rx_cap, Some(effective_deadline), pre_span)
                })
            } else {
                self.drain_rx_bounded(pre_rx_cap, Some(effective_deadline), pre_span)
            };
            #[cfg(not(target_os = "linux"))]
            let (processed, drained, hit_err) =
                self.drain_rx_bounded(pre_rx_cap, Some(effective_deadline), pre_span);
            if self.rt.io.is_some() {
                self.rt.used.rx = self.rt.used.rx.saturating_add(processed);
                self.rt.used.rx_drained = drained;
            }
            if hit_err {
                abort_scan_io(&self.motor_ids, &self.models, &mut snapshot, 0, dof, false);
                return Ok(snapshot);
            }
        }
        self.rt.type0_rx_counts = [0; crate::rt_core::mailbox::MAX_DOF];

        for axis in 0..dof {
            let slot = &mut snapshot.joints[axis];
            slot.motor_id = Some(u16::from(self.motor_ids[axis]));
            slot.model_name = Some(self.models[axis].name());
            // doc_based_unqualified: RobStride has no hardware-verified causal torque evidence yet.
            slot.torque_state = MotorScanTorqueState::Unknown;

            let now = self.now();
            if now >= effective_deadline {
                slot.responded = false;
                slot.error = Some("deadline_exceeded");
            } else {
                let remaining_axes = (dof - axis) as u32;
                let axis_slice = effective_deadline.saturating_duration_since(now) / remaining_axes.max(1);
                let axis_deadline = effective_deadline.min(now + axis_slice.min(MAX_AXIS_PROBE));

                match self.probe_device_id_scan(axis, axis_deadline, 32) {
                    Ok(ScanProbeOutcome::Replied(identity)) => {
                        slot.responded = true;
                        slot.mcu_uid = Some(identity.mcu_uid);
                    }
                    Ok(ScanProbeOutcome::DuplicateReply) => {
                        snapshot.late_or_ambiguous_reply = true;
                        slot.responded = false;
                        slot.error = Some("ambiguous_reply");
                    }
                    Ok(ScanProbeOutcome::NoReply) => {
                        slot.responded = false;
                        slot.error = Some("no_reply");
                    }
                    Ok(ScanProbeOutcome::TxBudgetOrDeadline) => {
                        slot.responded = false;
                        slot.error = Some(if self.rt.io.is_some() && self.now() < effective_deadline {
                            "tx_budget_exhausted"
                        } else {
                            "deadline_exceeded"
                        });
                    }
                    Err(err) => {
                        let is_tx = matches!(err, ArmDriverError::ProtocolStatic("CAN_TX_ERROR"));
                        abort_scan_io(&self.motor_ids, &self.models, &mut snapshot, axis, dof, is_tx);
                        break;
                    }
                }
            }

            if snapshot.joints[axis].responded {
                if let Some(v) = self.fresh_bus_voltage(axis, Duration::from_secs(5)) {
                    snapshot.joints[axis].voltage_v = v.is_finite().then_some(v);
                } else if self.supports_voltage(axis) && self.now() < effective_deadline {
                    let remaining_axes = (dof - axis) as u32;
                    let rem = effective_deadline.saturating_duration_since(self.now());
                    let v_slice = (rem / remaining_axes.max(1)).min(MAX_AXIS_VBUS);
                    if !v_slice.is_zero() {
                        match self.poll_bus_voltage_scan(axis, self.now() + v_slice, 16) {
                            Ok(Some(v)) => {
                                snapshot.joints[axis].voltage_v = v.is_finite().then_some(v);
                            }
                            Ok(None) => {}
                            Err(err) => {
                                let is_tx = matches!(err, ArmDriverError::ProtocolStatic("CAN_TX_ERROR"));
                                abort_scan_io(&self.motor_ids, &self.models, &mut snapshot, axis, dof, is_tx);
                                break;
                            }
                        }
                    }
                }
            }

            let slot = &mut snapshot.joints[axis];

            if let Some(fb_at) = self.last_feedback_instant.get(axis).copied().flatten() {
                if let Some(state) = self.cached_states.get(axis) {
                    slot.position_rad = state.position.is_finite().then_some(state.position);
                    slot.temperature_c = state.temperature.is_finite().then_some(state.temperature);
                }
                let age_ms = self
                    .since(fb_at)
                    .as_millis()
                    .min(u128::from(u64::MAX)) as u64;
                slot.feedback_age_ms = Some(age_ms);
            }
        }

        if !snapshot.aborted_on_rx_error && !snapshot.aborted_on_tx_error {
            for ax in 0..dof {
                let count = self.rt.type0_rx_counts.get(ax).copied().unwrap_or(0);
                if count > 1 {
                    snapshot.late_or_ambiguous_reply = true;
                    snapshot.joints[ax].responded = false;
                    snapshot.joints[ax].error = Some("ambiguous_reply");
                } else if count == 1
                    && !snapshot.joints[ax].responded
                    && snapshot.joints[ax].error == Some("no_reply")
                {
                    snapshot.late_or_ambiguous_reply = true;
                    snapshot.joints[ax].error = Some("late_reply");
                }
            }
        }

        Ok(snapshot)
    }
}

/// Hardware/documentation note for telemetry-only helpers.
#[allow(dead_code)]
const _: &str = crate::rt_core::executor::start_state::UNQUALIFIED_NOTICE;

impl<C: CanTransport> RobStrideArmDriver<C> {
    pub(super) fn observe_mode_status(&mut self, idx: usize, status: RobStrideModeStatus) {
        if self.last_mode_status[idx] == Some(RobStrideModeStatus::Motor)
            && status == RobStrideModeStatus::Reset
            && idx < 64
        {
            self.reset_detected_mask |= 1u64 << idx;
        }
        self.last_mode_status[idx] = Some(status);
    }

    pub(super) fn handle_non_feedback_frame(
        &mut self,
        frame: &CanFrame,
        rx_time: Option<CanRxTime>,
        deadline: Option<Instant>,
        survey: &mut Option<(Instant, &mut [AxisProbe])>,
    ) {
        if !frame.is_extended || frame.is_rtr || frame.dlc < 8 {
            return;
        }
        let comm_type = ((frame.id >> 24) & 0x1F) as u8;
        let decode_now = self.now();
        let Some(rx_t) = rx_time else {
            return;
        };
        let Ok((rx_at, _)) = can_rx_time_to_monotonic(&self.can, rx_t, decode_now) else {
            return;
        };

        match comm_type {
            robstride::TYPE_FAULT_FEEDBACK => {
                let Ok(fault) = robstride::unpack_fault_feedback_frame(frame) else {
                    return;
                };
                if fault.host_id != self.master_id {
                    return;
                }
                let Some(idx) = self.motor_ids.iter().position(|&id| id == fault.motor_id) else {
                    return;
                };
                self.detailed_fault_bits[idx] = fault.fault_bits;
                self.detailed_warning_bits[idx] = fault.warning_bits;
                if let Some((entered, out)) = survey.as_mut() {
                    if deadline.is_some_and(|dl| decode_now < dl)
                        && rx_at >= *entered
                        && fault.fault_bits != 0
                    {
                        let fault_code = ((fault.fault_bits & 0xFF) as u8).max(1);
                        match &mut out[idx] {
                            AxisProbe::Answered { fault: f, .. } => {
                                if f.is_none() {
                                    *f = Some(fault_code);
                                }
                            }
                            slot => {
                                *slot = AxisProbe::Answered {
                                    torque: TorqueReg::Unknown,
                                    fault: Some(fault_code),
                                    mode: None,
                                    position_fresh: false,
                                    at: rx_at,
                                };
                            }
                        }
                    }
                }
            }
            robstride::TYPE_PARAM_READ => {
                let Ok(reply) = robstride::unpack_param_read_reply(frame) else {
                    return;
                };
                if reply.host_id != self.master_id {
                    return;
                }
                let Some(idx) = self.motor_ids.iter().position(|&id| id == reply.motor_id) else {
                    return;
                };
                self.last_param_reply[idx] = Some((reply, rx_at));
                if reply.is_ok() && self.voltage_param_index[idx] == Some(reply.index) {
                    let volts = reply.as_f32();
                    if volts.is_finite() && volts >= 0.0 {
                        self.bus_voltage_v[idx] = Some(volts);
                        self.bus_voltage_instant[idx] = Some(rx_at);
                    }
                }
            }
            robstride::TYPE_GET_DEVICE_ID => {
                let Ok(identity) = robstride::unpack_get_device_id_reply(frame) else {
                    return;
                };
                if identity.responder_id != self.master_id
                    && identity.responder_id != robstride::BROADCAST_CAN_ID
                {
                    return;
                }
                let Some(idx) = self.motor_ids.iter().position(|&id| id == identity.motor_id)
                else {
                    return;
                };
                if idx < self.rt.type0_rx_counts.len() {
                    self.rt.type0_rx_counts[idx] = self.rt.type0_rx_counts[idx].saturating_add(1);
                }
                self.last_device_identity[idx] = Some((identity, rx_at));
            }
            _ => {}
        }
    }

    pub(super) fn has_any_fault(&self) -> bool {
        self.fault_flags.iter().any(|&f| f != 0)
            || self.detailed_fault_bits.iter().any(|&f| f != 0)
    }

    fn fault_decode_model_for_driver(&self) -> RobStrideModel {
        let Some(&first) = self.models.first() else {
            return RobStrideModel::Custom;
        };
        if self
            .models
            .iter()
            .all(|m| m.fault_profile() == first.fault_profile())
        {
            first
        } else {
            RobStrideModel::Custom
        }
    }

    pub(super) fn decode_driver_error(&self, code: u8) -> Option<String> {
        let mut out = String::new();
        let model = self.fault_decode_model_for_driver();
        robstride::write_type2_fault_summary_into(model, code, &mut out).then_some(out)
    }

    pub(super) fn decode_driver_error_static(&self, code: u8) -> Option<&'static str> {
        let model = self.fault_decode_model_for_driver();
        robstride::decode_type2_fault_single_static(model, code)
    }

    pub(super) fn format_hardware_fault_detail(&self) -> Option<String> {
        let mut out = String::new();
        self.write_fault_summary_into(&mut out, false).then_some(out)
    }

    pub(super) fn write_hardware_fault_detail_bounded(
        &self,
        out: &mut crate::safety::BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>,
    ) -> bool {
        self.write_fault_summary_into(out, true)
    }

    fn write_fault_summary_into(&self, out: &mut impl core::fmt::Write, with_prefix: bool) -> bool {
        for i in 0..self.motor_ids.len() {
            let flags = self.fault_flags[i];
            let detailed = self.detailed_fault_bits[i];
            if flags == 0 && detailed == 0 {
                continue;
            }
            let motor_id = self.motor_ids[i];
            let model = self.models[i];
            if with_prefix {
                let _ = out.write_str("Hardware fault: ");
            }
            let _ = write!(
                out,
                "RobStride Joint {i} (CAN ID 0x{motor_id:X}, model {}) reported ",
                model.name()
            );
            if flags != 0 {
                let _ = write!(out, "fault flags 0x{flags:02X} (");
                robstride::write_type2_fault_summary_into(model, flags, out);
                let _ = out.write_str(")");
            }
            if detailed != 0 {
                if flags != 0 {
                    let _ = out.write_str("; ");
                }
                let _ = write!(out, "detailed fault 0x{detailed:08X} (");
                robstride::write_type21_fault_summary_into(model, detailed, out);
                let _ = out.write_str(")");
            }
            return true;
        }
        false
    }
}
