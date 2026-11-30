//! Release contract on top of the existing CAN engine and arbitration.

use crate::driver::rt_contract::*;
use crate::driver::{
    ArmDriver, ArmDriverError, BoundedTxExt, JointTarget, DAMIAO_DISABLE_REPEATS,
    DAMIAO_FEEDBACK_VALID_WINDOW, EVIDENCE_PROBE_INTERVAL, SHUTDOWN_DISARM_PROOF_WINDOW,
    STOPPED_DISABLE_REQUEST_LIFETIME,
};
use crate::protocol::damiao;
use crate::rt_core::ops::RX_FRAME_BUDGET;
use crate::transport::CanTransport;
use std::time::{Duration, Instant};

use super::DamiaoArmDriver;

impl<C: CanTransport> DamiaoArmDriver<C> {
    fn declared_exempt_tx_bound(&self, class: ExemptTxClass) -> u16 {
        let axes = self.motor_ids.len().min(u16::MAX as usize) as u16;
        match class {
            // The existing pass cap includes continuity, including retry attempts.
            ExemptTxClass::WatchdogContinuity => {
                self.tx_budget.max_frames.min(u16::MAX as usize) as u16
            }
            // Initial dispatch and the full bounded repeat sequence.
            ExemptTxClass::RequestedDisable | ExemptTxClass::ClientParkDisable => {
                axes.saturating_mul(u16::from(DAMIAO_DISABLE_REPEATS))
            }
            // Bounded initial/continuation passes plus SAFE-HOLD retry work.
            ExemptTxClass::ProtectiveDisable => {
                axes.saturating_mul(u16::from(DAMIAO_DISABLE_REPEATS) + 1)
            }
            // Conservatively allow a full rest-gate request and shutdown proof in
            // one release, at the faster rest-probe cadence, plus a MIT recovery probe.
            ExemptTxClass::DisableProbe => {
                let rounds = (STOPPED_DISABLE_REQUEST_LIFETIME + SHUTDOWN_DISARM_PROOF_WINDOW)
                    .as_millis()
                    .div_ceil(EVIDENCE_PROBE_INTERVAL.as_millis())
                    as u16;
                axes.saturating_mul(rounds.saturating_add(1))
            }
        }
    }

    /// Per-axis acceptance bit written by the legacy feedback correlator.
    #[doc(hidden)]
    #[cfg(feature = "testing")]
    pub fn legacy_disarm_sample_accepted(&self, axis: usize) -> bool {
        self.motor_disarmed_after_enable[axis]
    }

    fn torque_observation(&self, axis: usize) -> TorqueEvidence {
        // CAN status carries the motor identity. The existing decoder admits it
        // after its RX boundary and advances the per-axis feedback sequence.
        // The boundary must already have been crossed at decode time. A later
        // empty read cannot retroactively qualify a status queued during TX.
        let mut evidence = TorqueEvidence::UNKNOWN;
        let Some(tx_seq) = self.rt_torque_tx_seq[axis] else {
            return self.startup_torque_observation(axis);
        };
        evidence.last_torque_tx_seq = tx_seq;
        let Some(at) = self.last_feedback_instant[axis] else {
            return evidence;
        };
        let seq = self.last_feedback_seq[axis];
        if self.awaiting_rx_boundary
            || seq <= tx_seq.max(self.motor_enable_seq[axis])
            || self.rt_feedback_boundary_seq[axis] <= tx_seq
            || self.since(at) > DAMIAO_FEEDBACK_VALID_WINDOW
        {
            return evidence;
        }
        let state = match self.motor_status[axis] {
            0 if self.motor_disarmed_after_enable[axis]
                && (!self.panic_disable_active || self.panic_disable_confirmed[axis]) =>
            {
                TorqueReg::Off
            }
            1 if self.motor_post_enable_feedback[axis] => TorqueReg::On,
            _ => return evidence,
        };
        TorqueEvidence {
            state,
            request_seq: seq,
            last_torque_tx_seq: tx_seq,
            at: Some(at),
            reads: 1,
        }
    }
}

impl<C: CanTransport> RtDriverExt for DamiaoArmDriver<C> {
    fn rt_io_bounds(&self) -> RtIoBounds {
        use ExemptTxClass::*;

        let mut exempt_tx = [ExemptTxBound::default(); ExemptTxClass::COUNT];
        for class in [
            WatchdogContinuity,
            RequestedDisable,
            ClientParkDisable,
            DisableProbe,
            ProtectiveDisable,
        ] {
            exempt_tx[class as usize] = ExemptTxBound {
                max_attempts: self.declared_exempt_tx_bound(class),
                // All these classes have a baseline path that may bypass the
                // owner cutoff. Individual operations can set stricter deadlines.
                may_cross_cutoff: true,
            };
        }
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: self.tx_budget.max_frames.min(u16::MAX as usize) as u16,
            max_rx_per_release: RX_FRAME_BUDGET,
            // Largest frame-start-to-return tail in the SG2002 reference window.
            worst_unit_time: Duration::from_micros(11_554),
            axis_watchdog: self
                .expected_timeout_counts
                .iter()
                .zip(&self.timeout_verified)
                .filter(|(counts, verified)| **verified && **counts != 0)
                .map(|(&counts, _)| {
                    Duration::from_micros(
                        u64::from(counts) * u64::from(damiao::TIMEOUT_UNIT_US_DOCUMENTED),
                    )
                })
                .min(),
            stall_limit: self.tx_budget.frame_max_age,
            evidence_reads_required: 1,
            exempt_tx,
        }
    }

    fn begin_release(&mut self, io: ReleaseIo) {
        self.rt_begin_rx_empty_seq = self.rx_empty_seq;
        self.control_release_managed = false;
        self.rt_ordinary_tx_attempts = 0;
        self.start_control_release(io.release_seq);
        self.control_release_managed = true;
        self.set_tx_release_deadline(Some(io.tx_cutoff));
        self.sync_release_budget_limits(io.rx_remaining, io.tx_remaining);
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        let used = ReleaseIoUsed {
            rx: self.release_rx_frames,
            tx: self.rt_ordinary_tx_attempts,
            rx_drained: self.last_read_drained && self.rx_empty_seq > self.rt_begin_rx_empty_seq,
        };
        self.set_tx_release_deadline(None);
        used
    }

    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let count = out.len().min(self.motor_ids.len());
        for (axis, slot) in out[..count].iter_mut().enumerate() {
            *slot = self.torque_observation(axis);
        }
        count
    }

    fn startup_probe(&mut self, deadline: Instant, out: &mut [AxisProbe]) -> ProbeReport {
        self.run_startup_survey(deadline, out)
    }

    fn startup_survey_hold_mask(&self) -> u64 {
        self.startup_probe.hold_on_mask
    }

    fn poll_startup_hold(&mut self, unheld: u64, eligible: u64, cutoff: Instant) -> u64 {
        self.poll_startup_hold_axes(unheld, eligible, cutoff)
    }

    fn startup_hold_on_mask(&self) -> u64 {
        self.startup_hold_live_on_mask()
    }

    fn begin_startup_hold_tracking(&mut self) {
        if !self.startup_hold_tracking {
            self.startup_hold_tracking = true;
            self.adopt_startup_hold_modes();
        }
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        self.write_estop_hold_bounded_impl(hold, true)?;
        let due = self.last_hold_tx_due_mask;
        let sent = self.last_hold_tx_sent_mask;
        let mut mask = 0;
        let mut unsent_mask = 0;
        for axis in 0..hold.len().min(32) {
            let slots = 3u64 << (axis * 2);
            if (due & !sent & slots) != 0 {
                unsent_mask |= 1 << axis;
            } else if (sent & slots) != 0 {
                mask |= 1 << axis;
            }
        }
        let stalled_axis = self.rt_expired_hold_axis.map(|axis| axis as u8);
        if self.external_pos_force_emitter {
            if let Some(axis) = self.active_pos_force_joint().filter(|&axis| axis < 64) {
                let external_mask = 1u64 << axis;
                return Ok(StopOutput::External {
                    external_mask,
                    sent_mask: mask & !external_mask,
                    unsent_mask: unsent_mask & !external_mask,
                    stalled_axis,
                });
            }
        }
        Ok(if let Some(axis) = stalled_axis {
            StopOutput::Stalled { axis }
        } else if unsent_mask == 0 {
            StopOutput::Sent { mask }
        } else {
            StopOutput::Deferred { unsent_mask }
        })
    }
}
