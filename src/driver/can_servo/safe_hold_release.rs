//! Damiao verified-rest exit submits one disable per motor. SocketCAN only confirms
//! kernel enqueue. Reuse the MIT recovery protocol's register barrier and separately
//! drained status probe rounds to establish fresh Off without a second disable.

use std::time::Instant;

use crate::driver::{
    ArmDriverError, Deadline, STOPPED_DISABLE_REQUEST_LIFETIME, TorqueOutcome, TorqueProgress,
};
use crate::protocol::damiao;
use crate::transport::CanTransport;

use super::{
    ContinuityBypass, DamiaoArmDriver, MAX_MODE_JOINTS, MitExpiryAxisState, REGISTER_REPLY_TIMEOUT,
    TxKind, TxRefusal,
};

impl<C: CanTransport> DamiaoArmDriver<C> {
    pub(super) fn safe_hold_release_active(&self) -> bool {
        self.safe_hold_release_axes.iter().any(Option::is_some)
    }

    pub(super) fn service_safe_hold_release(
        &mut self,
        estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
        started_at: Instant,
        deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let axes = self.motor_ids.len();
        if axes == 0
            || axes > self.safe_hold_release_axes.len()
            || !self.can.supports_nonblocking_rt()
            || !self.can.flush_is_noop()
        {
            return Err(ArmDriverError::ProtocolStatic(
                "SAFE-HOLD Release needs immediate bounded CAN submission",
            ));
        }
        if !estop.release_dispatching() && (0..axes).any(|axis| self.startup_status_pending(axis)) {
            return Ok(TorqueProgress::Pending { wake: self.now() });
        }
        for axis in 0..axes {
            match self.safe_hold_release_axes[axis] {
                Some(proof) if proof.dis_tx.is_some() => continue,
                Some(_) => {
                    return Err(ArmDriverError::ProtocolStatic(
                        "SAFE-HOLD disable delivery is uncertain",
                    ));
                }
                None => {}
            }
            match self.send_safe_hold_release(axis, started_at, deadline, estop) {
                Ok((_, seq, at, _)) => {
                    if !self.safe_hold_release_active() {
                        self.comm_reg_reply_len = 0;
                        self.comm_reg_reply_overflow = false;
                    }
                    self.safe_hold_release_axes[axis] = Some(MitExpiryAxisState {
                        dis_tx: Some((seq, at)),
                        ..MitExpiryAxisState::default()
                    });
                    self.disable_dispatched_mask |= 1 << axis;
                    self.disable_rest_established = true;
                }
                Err(TxRefusal::DeadlinePassed | TxRefusal::Deferred) => {
                    return Ok(TorqueProgress::Pending { wake: self.now() });
                }
                Err(TxRefusal::DisableWaitEvidence) => {
                    return Ok(TorqueProgress::Pending { wake: self.now() });
                }
                Err(TxRefusal::Transport(error)) if error.is_tx_backpressure() => {
                    return Ok(TorqueProgress::Pending { wake: self.now() });
                }
                Err(TxRefusal::Transport(error)) => {
                    // An occupied slot with no TX marker cannot prove Off.
                    self.safe_hold_release_axes[axis] = Some(MitExpiryAxisState::default());
                    return Err(error.into());
                }
                Err(refusal) => return Err(Self::refusal_to_driver_err(refusal)),
            }
        }
        self.service_safe_hold_release_proof(
            axes,
            started_at + STOPPED_DISABLE_REQUEST_LIFETIME,
            deadline,
        )
    }

    fn service_safe_hold_release_proof(
        &mut self,
        n: usize,
        proof_deadline: Instant,
        release_deadline: Instant,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let now = self.now();
        if now >= proof_deadline {
            return Err(ArmDriverError::ProtocolStatic(
                "SAFE-HOLD disable proof expired",
            ));
        }
        if !self.last_read_drained || self.awaiting_rx_boundary || self.rx_seq != self.rx_empty_seq
        {
            return Ok(TorqueProgress::Pending { wake: now });
        }
        let mut axes = [MitExpiryAxisState::default(); MAX_MODE_JOINTS];
        for (state, slot) in axes[..n].iter_mut().zip(self.safe_hold_release_axes.iter()) {
            if let Some(proof) = slot {
                *state = *proof;
            }
        }
        if axes[..n]
            .iter()
            .any(|axis| axis.dis_tx.is_some_and(|(seq, _)| seq >= self.rx_empty_seq))
        {
            return Ok(TorqueProgress::Pending { wake: now });
        }
        let (invalid, _) = self.harvest_mit_expiry_confirmations_into(
            now,
            proof_deadline,
            n,
            0,
            REGISTER_REPLY_TIMEOUT,
            &mut axes,
        );
        if invalid != 0 {
            return Err(ArmDriverError::ProtocolStatic(
                "SAFE-HOLD disable reply was ambiguous",
            ));
        }
        if (0..n)
            .all(|i| self.is_mit_expiry_axis_causally_disabled(now, proof_deadline, i, 0, &axes[i]))
        {
            return Ok(TorqueProgress::Done(TorqueOutcome::Confirmed));
        }
        let deadline = release_deadline.min(proof_deadline);
        for (i, proof) in axes[..n].iter_mut().enumerate() {
            self.send_safe_hold_release_probe(i, proof, deadline)?;
            self.safe_hold_release_axes[i] = Some(*proof);
        }
        Ok(TorqueProgress::Pending { wake: now })
    }

    fn send_safe_hold_release_probe(
        &mut self,
        axis: usize,
        proof: &mut MitExpiryAxisState,
        deadline: Instant,
    ) -> Result<(), ArmDriverError> {
        let id = self.motor_ids[axis];
        let (tx, frame) = if proof.barrier_ack.is_none() {
            (
                &mut proof.barrier_tx,
                damiao::build_read_register_frame(id, damiao::RID_CTRL_MODE),
            )
        } else if proof.probe1_ack.is_none() {
            (&mut proof.probe1_tx, damiao::build_refresh_frame(id))
        } else if proof.probe2_ack.is_none() {
            (&mut proof.probe2_tx, damiao::build_refresh_frame(id))
        } else {
            return Ok(());
        };
        if let Some((_, at, _)) = *tx {
            if self.since(at) >= REGISTER_REPLY_TIMEOUT {
                return Err(ArmDriverError::ProtocolStatic(
                    "SAFE-HOLD disable probe got no reply",
                ));
            }
            return Ok(());
        }
        if proof.probe1_ack.is_some_and(|(_, at)| at >= self.now()) {
            return Ok(());
        }
        // DisableProbe is the existing read-only exemption. No motion or enable
        // traffic can join this window, even if a later E-stop is pending.
        match self.send(
            TxKind::DisableProbe,
            None,
            Some(Deadline { at: deadline }),
            false,
            ContinuityBypass::None,
            None,
            &mut None,
            |_| Some(frame),
        ) {
            Ok((_, seq, at, offset)) => {
                *tx = Some((seq, at, offset));
                if proof.barrier_ack.is_some() {
                    proof.open_reply_window(at);
                }
                Ok(())
            }
            Err(TxRefusal::DeadlinePassed | TxRefusal::Deferred) => Ok(()),
            Err(TxRefusal::Transport(err)) if err.is_tx_backpressure() => Ok(()),
            Err(refusal) => Err(Self::refusal_to_driver_err(refusal)),
        }
    }
}
