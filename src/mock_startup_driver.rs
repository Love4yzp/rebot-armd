//! In-memory driver fixture for subprocess tests using the mock startup gate.

use std::fs::{File, OpenOptions};
use std::io::Write;
use std::path::Path;

use armd::driver::{
    ArmDriver, ArmDriverError, DisableKind, DriverCapabilities, EnableState, JointTarget,
    TorqueOutcome, TorqueProgress,
};
use armd::model::JointState;

pub(super) struct MockStartupDriver {
    disables: File,
    dof: usize,
    enabled: bool,
}

impl MockStartupDriver {
    pub(super) fn open(path: &Path, dof: usize) -> std::io::Result<Self> {
        Ok(Self {
            disables: OpenOptions::new().append(true).open(path)?,
            dof,
            enabled: false,
        })
    }

    pub(super) fn with_energized_start(mut self) -> Self {
        self.enabled = true;
        self
    }

    fn probe_startup(
        &mut self,
        _: std::time::Instant,
        out: &mut [armd::driver::rt_contract::AxisProbe],
    ) -> armd::driver::rt_contract::ProbeReport {
        use armd::driver::rt_contract::{AxisProbe, ProbeReport, TorqueReg};

        if !self.enabled {
            return armd::driver::rt_contract::testing::disarmed_probe(out);
        }
        out.fill(AxisProbe::Answered {
            torque: TorqueReg::On,
            fault: None,
            mode: None,
            position_fresh: true,
            at: std::time::Instant::now(),
        });
        ProbeReport::PASSIVE
    }

    fn disable(&mut self, kind: impl std::fmt::Debug) -> Result<(), ArmDriverError> {
        writeln!(self.disables, "{kind:?}")
            .map_err(|err| ArmDriverError::Protocol(err.to_string()))?;
        self.enabled = false;
        Ok(())
    }
}

armd::memory_rt_ext!(MockStartupDriver, MockStartupDriver::probe_startup);

impl ArmDriver for MockStartupDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            ..Default::default()
        }
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn is_enabled(&self) -> bool {
        self.enabled
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![
            JointState {
                position: 1.0,
                velocity: 0.2,
                ..JointState::default()
            };
            self.dof
        ])
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        if enabled {
            self.enabled = true;
            Ok(())
        } else {
            self.disable("untyped disable")
        }
    }

    fn begin_disable_torque_budgeted(
        &mut self,
        kind: DisableKind,
        _: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.begin_disable_torque(kind)
    }

    fn begin_disable_torque(
        &mut self,
        kind: DisableKind,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.disable(kind)?;
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
}
