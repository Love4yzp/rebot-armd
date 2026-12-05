//! FashionStar profile configuration, half-duplex serial wiring, bounded status polling,
//! and age-aware temperature/voltage/current telemetry publication.
//!
//! Qualification status remains `doc_based_unqualified`: `CMD_QUERY_STATUS (0x1E)` telemetry
//! is diagnostic/monitoring only and never claims hardware torque confirmation.

use std::time::{Duration, Instant};

use super::*;
use crate::driver::rt_contract::{ReleaseIo, RtDriverExt};
use crate::protocol::fashionstar::{
    self, FashionStarAngleParams, FashionStarAxisTelemetry, FashionStarConfigError,
    FashionStarDiagnostics, FashionStarDriverConfig, FashionStarModelCheckConfig,
    FashionStarStatusPollConfig, FashionStarStatusSample, FashionStarTelemetry,
    ValidatedFashionStarConfig, QUALIFICATION_STATUS,
};
#[cfg(target_os = "linux")]
use crate::transport::{SerialTransport, SerialTransportConfig};

impl<T: Transport> FashionStarArmDriver<T> {
    /// Construct a driver from a profile configuration after validating port, baud rate, unique
    /// unicast servo IDs, per-axis interval/power parameters, status-poll settings, and optional
    /// read-only model check.
    pub fn from_config(
        transport: T,
        config: FashionStarDriverConfig,
    ) -> Result<Self, FashionStarConfigError> {
        let validated = config.validate()?;
        Ok(Self::from_validated_config(transport, validated))
    }

    /// Construct a driver from an already-validated [`ValidatedFashionStarConfig`].
    pub fn from_validated_config(transport: T, config: ValidatedFashionStarConfig) -> Self {
        let servo_ids: Vec<u8> = config.joints.iter().map(|j| j.servo_id).collect();
        let angle_params: Vec<FashionStarAngleParams> =
            config.joints.iter().map(|j| j.angle_params).collect();
        let zero_offsets: Vec<u16> = config.joints.iter().map(|j| j.zero_offset).collect();
        let mut drv = Self::new(transport, servo_ids);
        drv.port = Some(config.port);
        drv.baud_rate = Some(config.baud_rate);
        drv.angle_params = angle_params;
        drv.zero_offsets = zero_offsets;
        drv.status_poll_config = config.status_poll;
        drv.model_check = config.model_check;
        drv
    }

    /// Override per-axis `CMD_SET_SERVO_ANGLE` output parameters (`interval_ms`, `power_limit`).
    pub fn with_angle_params(
        mut self,
        params: Vec<FashionStarAngleParams>,
    ) -> Result<Self, FashionStarConfigError> {
        if params.len() != self.servo_ids.len() {
            return Err(FashionStarConfigError::ProfileError(format!(
                "angle_params length ({}) does not match servo_ids length ({})",
                params.len(),
                self.servo_ids.len()
            )));
        }
        for (axis, param) in params.iter().enumerate() {
            param.validate(axis)?;
        }
        self.angle_params = params;
        Ok(self)
    }

    /// Configure bounded `CMD_QUERY_STATUS (0x1E)` polling cadence, telemetry expiry age, and
    /// profile-verified status-byte masks.
    pub fn with_status_poll_config(
        mut self,
        config: FashionStarStatusPollConfig,
    ) -> Result<Self, FashionStarConfigError> {
        config.validate()?;
        self.status_poll_config = config;
        Ok(self)
    }

    /// Configure optional read-only model/identity check for bounded Ping discovery.
    pub fn with_model_check(
        mut self,
        model_check: Option<FashionStarModelCheckConfig>,
    ) -> Result<Self, FashionStarConfigError> {
        if let Some(mc) = &model_check {
            mc.validate()?;
        }
        self.model_check = model_check;
        Ok(self)
    }

    /// Explicit qualification tag (`"doc_based_unqualified"`).
    pub const fn qualification(&self) -> &'static str {
        QUALIFICATION_STATUS
    }

    pub fn servo_ids(&self) -> &[u8] {
        &self.servo_ids
    }

    pub fn serial_port(&self) -> Option<&str> {
        self.port.as_deref()
    }

    pub fn baud_rate(&self) -> Option<u32> {
        self.baud_rate
    }

    pub fn angle_params(&self, axis: usize) -> Option<FashionStarAngleParams> {
        self.angle_params.get(axis).copied()
    }

    pub fn status_poll_config(&self) -> &FashionStarStatusPollConfig {
        &self.status_poll_config
    }

    pub fn model_check(&self) -> Option<&FashionStarModelCheckConfig> {
        self.model_check.as_ref()
    }

    pub fn diagnostics(&self) -> FashionStarDiagnostics {
        self.diagnostics
    }

    /// Advisory bitmask of axes that reported a configured power-reset status bit or brownout
    /// voltage drop. Never substitutes for hardware torque confirmation.
    pub fn power_reset_detected_mask(&self) -> u64 {
        self.power_reset_detected_mask
    }

    pub fn clear_power_reset_detected(&mut self) {
        self.power_reset_detected_mask = 0;
    }

    /// Return the latest `CMD_QUERY_STATUS` sample for `axis` only if its age is `<= max_age`.
    pub fn fresh_status_sample(
        &self,
        axis: usize,
        max_age: Duration,
    ) -> Option<FashionStarStatusSample> {
        let sample = self.status_samples.get(axis).copied().flatten()?;
        if self.since(sample.received_at) > max_age {
            return None;
        }
        Some(sample)
    }

    /// Age-aware temperature (°C) for `axis` (`None` when absent or older than `max_age`).
    pub fn fresh_temperature(&self, axis: usize, max_age: Duration) -> Option<f32> {
        let sample = self.fresh_status_sample(axis, max_age)?;
        sample.temperature_c.is_finite().then_some(sample.temperature_c)
    }

    /// Age-aware supply voltage (V) for `axis` (`None` when absent or older than `max_age`).
    pub fn fresh_voltage(&self, axis: usize, max_age: Duration) -> Option<f32> {
        let sample = self.fresh_status_sample(axis, max_age)?;
        (sample.voltage_v.is_finite() && sample.voltage_v >= 0.0).then_some(sample.voltage_v)
    }

    /// Age-aware current (mA) for `axis` (`None` when absent or older than `max_age`).
    pub fn fresh_current_ma(&self, axis: usize, max_age: Duration) -> Option<f32> {
        let sample = self.fresh_status_sample(axis, max_age)?;
        sample.current_ma.is_finite().then_some(sample.current_ma)
    }

    /// Age-aware telemetry snapshot for `axis` using `status_poll_config.telemetry_max_age`.
    pub fn axis_telemetry(&self, axis: usize) -> Option<FashionStarAxisTelemetry> {
        let &servo_id = self.servo_ids.get(axis)?;
        let Some(sample) = self.status_samples.get(axis).copied().flatten() else {
            return Some(FashionStarAxisTelemetry::empty(servo_id));
        };
        let age = self.since(sample.received_at);
        let fresh = age <= self.status_poll_config.telemetry_max_age;
        Some(FashionStarAxisTelemetry {
            servo_id,
            temperature_c: (fresh && sample.temperature_c.is_finite())
                .then_some(sample.temperature_c),
            voltage_v: (fresh && sample.voltage_v.is_finite() && sample.voltage_v >= 0.0)
                .then_some(sample.voltage_v),
            current_ma: (fresh && sample.current_ma.is_finite()).then_some(sample.current_ma),
            raw_status: fresh.then_some(sample.raw_status),
            active_fault_bits: if fresh { sample.active_fault_bits } else { 0 },
            status_bits_verified: sample.status_bits_verified,
            age: Some(age),
            fresh,
            seq: sample.seq,
        })
    }

    pub fn all_axis_telemetry(&self) -> Vec<FashionStarAxisTelemetry> {
        (0..self.servo_ids.len())
            .filter_map(|axis| self.axis_telemetry(axis))
            .collect()
    }

    /// Zero-allocation age-aware telemetry snapshot into caller-owned slice.
    pub fn all_axis_telemetry_into(&self, out: &mut [FashionStarAxisTelemetry]) -> usize {
        let count = out.len().min(self.servo_ids.len());
        for (axis, slot) in out[..count].iter_mut().enumerate() {
            if let Some(telem) = self.axis_telemetry(axis) {
                *slot = telem;
            }
        }
        count
    }

    pub fn temperatures_into(&self, out: &mut [Option<f32>]) -> usize {
        let max_age = self.status_poll_config.telemetry_max_age;
        let count = out.len().min(self.servo_ids.len());
        for (axis, slot) in out[..count].iter_mut().enumerate() {
            *slot = self.fresh_temperature(axis, max_age);
        }
        count
    }

    pub fn bus_voltages_into(&self, out: &mut [Option<f32>]) -> usize {
        let max_age = self.status_poll_config.telemetry_max_age;
        let count = out.len().min(self.servo_ids.len());
        for (axis, slot) in out[..count].iter_mut().enumerate() {
            *slot = self.fresh_voltage(axis, max_age);
        }
        count
    }

    pub fn bus_currents_ma_into(&self, out: &mut [Option<f32>]) -> usize {
        let max_age = self.status_poll_config.telemetry_max_age;
        let count = out.len().min(self.servo_ids.len());
        for (axis, slot) in out[..count].iter_mut().enumerate() {
            *slot = self.fresh_current_ma(axis, max_age);
        }
        count
    }

    pub fn status_ages_into(&self, out: &mut [Option<Duration>]) -> usize {
        let count = out.len().min(self.servo_ids.len());
        for (axis, slot) in out[..count].iter_mut().enumerate() {
            *slot = self.status_samples[axis].map(|s| self.since(s.received_at));
        }
        count
    }

    pub(super) fn has_fresh_status_all(&self) -> bool {
        if self.servo_ids.is_empty() {
            return false;
        }
        let max_age = self.status_poll_config.telemetry_max_age;
        (0..self.servo_ids.len()).all(|axis| self.fresh_status_sample(axis, max_age).is_some())
    }

    pub(super) fn fresh_raw_statuses(&self) -> Option<Vec<u8>> {
        if !self.has_fresh_status_all() {
            return None;
        }
        let max_age = self.status_poll_config.telemetry_max_age;
        let mut out = Vec::with_capacity(self.servo_ids.len());
        for axis in 0..self.servo_ids.len() {
            out.push(self.fresh_status_sample(axis, max_age)?.raw_status);
        }
        Some(out)
    }

    pub(super) fn check_fresh_status_faults(&self) -> Result<(), ArmDriverError> {
        let max_age = self.status_poll_config.telemetry_max_age;
        for axis in 0..self.servo_ids.len() {
            let Some(sample) = self.fresh_status_sample(axis, max_age) else {
                continue;
            };
            if sample.status_bits_verified && sample.active_fault_bits != 0 {
                let flags = fashionstar::decode_status_flags(
                    sample.raw_status,
                    &self.status_poll_config.status_bits,
                );
                let label = flags.fault_label().unwrap_or("FashionStar Status Fault");
                return Err(ArmDriverError::HardwareFault(format!(
                    "FashionStar servo ID {} (joint {}): {} (status=0x{:02X}, fault_bits=0x{:02X})",
                    sample.id,
                    axis + 1,
                    label,
                    sample.raw_status,
                    sample.active_fault_bits
                )));
            }
        }
        Ok(())
    }

    pub(super) fn rt_accept_status(
        &mut self,
        axis: usize,
        _issued: Instant,
        telemetry: FashionStarTelemetry,
        at: Instant,
    ) -> FashionStarStatusSample {
        let flags = fashionstar::decode_status_flags(
            telemetry.status,
            &self.status_poll_config.status_bits,
        );
        let brownout = self
            .status_poll_config
            .status_bits
            .brownout_voltage_v
            .is_some_and(|min_v| telemetry.voltage_v.is_finite() && telemetry.voltage_v < min_v);
        if flags.power_reset || brownout {
            if axis < 64 {
                self.power_reset_detected_mask |= 1u64 << axis;
            }
            self.diagnostics.power_resets_detected += 1;
            self.rest_pose_window[axis].reset();
            self.feedback_continuity_epoch[axis] =
                self.feedback_continuity_epoch[axis].wrapping_add(1);
        }

        self.status_seq[axis] = self.status_seq[axis].wrapping_add(1);
        let sample = FashionStarStatusSample {
            id: telemetry.id,
            temperature_c: telemetry.temperature_c,
            voltage_v: telemetry.voltage_v,
            current_ma: telemetry.current_ma,
            raw_status: telemetry.status,
            active_fault_bits: flags.active_fault_bits,
            status_bits_verified: flags.bits_verified,
            received_at: at,
            seq: self.status_seq[axis],
        };
        self.status_samples[axis] = Some(sample);
        if telemetry.temperature_c.is_finite() {
            self.cached_states[axis].temperature = telemetry.temperature_c;
        }
        self.diagnostics.status_replies_accepted += 1;
        sample
    }

    /// Bounded per-release status polling inside `service_post_output`.
    ///
    /// Runs at most one `CMD_QUERY_STATUS (0x1E)` query per release when `poll_interval` is
    /// configured, never preempting motion, hold, disable, or hold-pose prerequisite angle reads,
    /// and enforcing the same half-duplex query-ID reuse fence as angle polling.
    pub(super) fn rt_poll_status(&mut self, io: ReleaseIo) -> Result<(), ArmDriverError> {
        let Some(poll_interval) = self.status_poll_config.poll_interval else {
            return Ok(());
        };
        if io.tx_remaining == self.rt.used.tx - self.rt.protective_attempts
            || self.rt.used.rx >= io.rx_remaining
            || self.now() >= io.tx_cutoff
            || self.rt.protective_mask != 0
            || self.rt.enable.is_some()
            || (self.rt.hold_pose_needed & self.hold_debt()) != 0
            || !self.rt_query_line_ready()
        {
            return Ok(());
        }
        let dof = self.servo_ids.len();
        if dof == 0 {
            return Ok(());
        }
        let mut due_mask = 0u64;
        for axis in 0..dof {
            if self.rt.status_expired_this_release & (1 << axis) != 0 {
                continue;
            }
            let due = self.status_samples[axis]
                .is_none_or(|sample| self.since(sample.received_at) >= poll_interval);
            if due {
                due_mask |= 1 << axis;
            }
        }
        if due_mask == 0 {
            return Ok(());
        }

        self.rt_authorize_read()?;
        let pick_axis = |driver: &Self, allowed: u64| {
            (0..dof)
                .map(|offset| (driver.status_poll_cursor + offset) % dof)
                .find(|&axis| allowed & (1 << axis) != 0)
        };
        let Some(mut axis) = pick_axis(self, due_mask) else {
            return Ok(());
        };
        if self.rt.status_issued & (1 << axis) != 0 && !self.rt_query_fence(io.tx_cutoff)? {
            let Some(unissued) = pick_axis(self, due_mask & !self.rt.status_issued) else {
                return Ok(());
            };
            axis = unissued;
        }
        if self.rt_send_query(axis, fashionstar::CMD_QUERY_STATUS)? {
            self.status_poll_cursor = (axis + 1) % dof;
            self.rt_drain_input(io.tx_cutoff, io.rx_remaining, rt::MAX_READ_CALLS, true)?;
        }
        Ok(())
    }

    /// Off-RT bounded single-axis `CMD_QUERY_STATUS (0x1E)` poll with half-duplex fencing and
    /// delayed same-shape reply rejection.
    pub fn poll_status_bounded(
        &mut self,
        axis: usize,
        deadline: Instant,
        max_rx: u16,
    ) -> Result<Option<FashionStarStatusSample>, ArmDriverError> {
        if axis >= self.servo_ids.len() {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.servo_ids.len(),
                actual: axis + 1,
            });
        }
        if self.rt_active() {
            return Err(ArmDriverError::ProtocolStatic(
                "FashionStar status poll is not permitted during an active RT release",
            ));
        }
        if !self.rt_available() {
            return Err(ArmDriverError::ProtocolStatic(
                "FashionStar bounded serial I/O is not installed",
            ));
        }
        self.strict_stop_check(None)?;
        if max_rx == 0 || self.now() >= deadline {
            return Ok(None);
        }

        let start_seq = self.status_seq[axis];
        let previous_release = (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        );
        let rx_cap = max_rx.min(rt::MAX_RX);
        self.begin_release(ReleaseIo {
            release_seq: self.control_release_id.wrapping_add(1),
            tx_cutoff: deadline,
            rx_remaining: rx_cap,
            tx_remaining: self.rt_io_bounds().max_tx_per_release,
        });

        let mut sent = false;
        let result = (|| -> Result<Option<FashionStarStatusSample>, ArmDriverError> {
            while self.now() < deadline && self.rt.used.rx < rx_cap {
                self.rt_expire_query(self.now());
                self.rt_drain_input(deadline, rx_cap, rt::MAX_READ_CALLS, true)?;
                if self.status_seq[axis] > start_seq {
                    return Ok(self.status_samples[axis]);
                }
                if sent && self.rt.pending_query.is_none() {
                    return Ok(None);
                }
                if !sent && self.rt_query_line_ready() {
                    let fence_needed = self.rt.status_issued & (1 << axis) != 0;
                    let fenced = !fence_needed || self.rt_query_fence(deadline)?;
                    if fenced
                        && self.rt_send_query_expiring(
                            axis,
                            fashionstar::CMD_QUERY_STATUS,
                            Some(deadline),
                        )?
                    {
                        sent = true;
                        self.rt_drain_input(deadline, rx_cap, rt::MAX_READ_CALLS, true)?;
                        if self.status_seq[axis] > start_seq {
                            return Ok(self.status_samples[axis]);
                        }
                        if self.rt.pending_query.is_none() {
                            return Ok(None);
                        }
                    }
                }
                let rem = deadline.saturating_duration_since(self.now());
                if rem.is_zero() {
                    break;
                }
                self.rt_sleep_step(rem.min(Duration::from_millis(1)));
                self.rt.read_calls = 0;
                self.rt.parse_steps = 0;
                self.rt.recovery_attempted = false;
                if !sent {
                    self.rt.used.tx = 0;
                }
            }
            Ok(self.status_samples[axis].filter(|s| s.seq > start_seq))
        })();

        if self.rt.pending_query.is_some() {
            self.rt.pending_query = None;
            self.diagnostics.query_timeouts += 1;
            self.poison_line(self.now());
        }
        self.end_release();
        (
            self.control_release_id,
            self.control_release_managed,
            self.tx_release_deadline,
        ) = previous_release;
        result
    }

    /// Off-RT bounded status sweep across all configured axes within a shared deadline.
    pub fn poll_all_status_bounded(
        &mut self,
        deadline: Instant,
        max_rx_per_axis: u16,
    ) -> Result<Vec<Option<FashionStarStatusSample>>, ArmDriverError> {
        let dof = self.servo_ids.len();
        let mut results = Vec::with_capacity(dof);
        for axis in 0..dof {
            let rem = deadline.saturating_duration_since(self.now());
            if rem.is_zero() {
                results.resize(dof, None);
                break;
            }
            let remaining_axes = (dof - axis) as u32;
            let slice = (rem / remaining_axes).max(Duration::from_millis(1));
            let axis_deadline = (self.now() + slice).min(deadline);
            results.push(self.poll_status_bounded(axis, axis_deadline, max_rx_per_axis)?);
        }
        Ok(results)
    }
}

#[cfg(target_os = "linux")]
impl FashionStarArmDriver<SerialTransport> {
    /// Wire the Linux [`SerialTransport`] half-duplex bounded I/O and recovery primitives into
    /// this driver.
    pub fn with_half_duplex_serial(mut self) -> Self {
        if self.port.is_none() {
            self.port = Some(self.transport.config().port.clone());
        }
        if self.baud_rate.is_none() {
            self.baud_rate = Some(self.transport.config().baud_rate);
        }
        self.with_bounded_serial_io(
            SerialTransport::half_duplex_read,
            SerialTransport::half_duplex_write,
            SerialTransport::half_duplex_recover,
        )
    }

    /// Construct a half-duplex FashionStar driver from an open [`SerialTransport`] and a
    /// validated profile configuration, failing closed if the transport's port or baud rate does
    /// not match the configuration.
    pub fn from_serial_transport(
        transport: SerialTransport,
        config: ValidatedFashionStarConfig,
    ) -> Result<Self, FashionStarConfigError> {
        let actual_port = transport.config().port.clone();
        let actual_baud = transport.config().baud_rate;
        if actual_port != config.port || actual_baud != config.baud_rate {
            return Err(FashionStarConfigError::TransportMismatch {
                expected_port: config.port,
                expected_baud: config.baud_rate,
                actual_port,
                actual_baud,
            });
        }
        let transport = transport.with_half_duplex_profile(config.half_duplex.clone());
        Ok(Self::from_validated_config(transport, config).with_half_duplex_serial())
    }

    /// Validate `config`, open the configured Linux serial port with its half-duplex timing
    /// profile, and return a ready bounded half-duplex [`FashionStarArmDriver`].
    pub fn open_half_duplex_serial(
        config: FashionStarDriverConfig,
    ) -> Result<Self, ArmDriverError> {
        let validated = config
            .validate()
            .map_err(|e| ArmDriverError::Protocol(e.to_string()))?;
        let serial = SerialTransport::open(SerialTransportConfig {
            port: validated.port.clone(),
            baud_rate: validated.baud_rate,
            timeout: Duration::from_millis(5),
            low_latency_1ms: true,
            rs485_rts_on_send: None,
        })?
        .with_half_duplex_profile(validated.half_duplex.clone());
        Ok(Self::from_validated_config(serial, validated).with_half_duplex_serial())
    }
}
