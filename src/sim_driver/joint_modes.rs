use super::{SimArmDriver, SimMode};
use crate::driver::{ArmDriverError, JointMode, JointModeExt, JointTarget};
use crate::torque::MotorWriteOutcome;
use std::time::{Duration, Instant};

const MODE_UNCONFIRMED: &str =
    "Simulator did not confirm the joint modes. Check that rebot-sim is running and reconnect before retrying gravity compensation.";
const MODE_CONFIRM_TIMEOUT: Duration = Duration::from_millis(80);

impl JointModeExt for SimArmDriver {
    fn take_recovery_writes_into(&mut self, out: &mut Vec<usize>) {
        out.clear();
    }

    fn supports_mit_mode_switch(&self) -> bool {
        true
    }

    fn joint_modes_uncertain(&self) -> bool {
        self.modes_uncertain
    }

    fn set_joint_modes(
        &mut self,
        modes: &[JointMode],
        hold: &[JointTarget],
    ) -> Result<(), ArmDriverError> {
        if modes.len() != self.dof || hold.len() != self.dof {
            return Err(ArmDriverError::JointCountMismatch {
                expected: self.dof,
                actual: modes.len().min(hold.len()),
            });
        }
        self.estop_check()?;
        if self.writer.is_rt() || self.release.is_some() {
            return Err(ArmDriverError::ProtocolStatic(
                "Simulator mode confirmation is unavailable on this control path. Check simulator protocol compatibility.",
            ));
        }
        let previous = self.modes.clone();
        self.modes.copy_from_slice(modes);
        let sent = self.send_joint_targets(hold);
        self.modes = previous;
        let (seq, outcome) = sent?;
        if outcome != MotorWriteOutcome::Sent {
            return Err(ArmDriverError::ProtocolStatic(MODE_UNCONFIRMED));
        }

        // A local send only establishes that the socket accepted the packet.
        self.modes_uncertain = true;
        let deadline = Instant::now() + MODE_CONFIRM_TIMEOUT;
        loop {
            self.estop_check()?;
            let matches = self.shared.try_lock().ok().is_some_and(|rx| {
                rx.received_at
                    .is_some_and(|received_at| received_at <= deadline)
                    && rx.latest.as_ref().is_some_and(|state| {
                        state.session == self.writer_session
                            && state.writer_id == self.writer_id
                            && state.mode_seq.iter().all(|&mode_seq| mode_seq == seq)
                            && state.modes.iter().zip(modes).all(|(actual, requested)| {
                                matches!(
                                    (actual, requested),
                                    (SimMode::PosVel, JointMode::Position)
                                        | (SimMode::Mit, JointMode::Mit)
                                )
                            })
                    })
            });
            if matches {
                self.modes.copy_from_slice(modes);
                self.modes_uncertain = false;
                return Ok(());
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(ArmDriverError::ProtocolStatic(MODE_UNCONFIRMED));
            }
            std::thread::sleep(remaining.min(Duration::from_millis(1)));
        }
    }
}
