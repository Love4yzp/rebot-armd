use super::{SIM_FEEDBACK_STALE, Shared, SimArmDriver, SimMode, SimTarget};
use crate::driver::JointMode;
use crate::driver::rt_contract::{AxisProbe, ProbeFailure, ProbeReport, TorqueReg};
use std::sync::TryLockError;
use std::time::{Duration, Instant};

pub(super) struct HoldTx {
    seq: u64,
    at: Instant,
    mask: u64,
}

impl HoldTx {
    pub(super) fn new(seq: u64, at: Instant, targets: &[Option<SimTarget>]) -> Self {
        let mut mask = 0;
        for (axis, target) in targets.iter().take(u64::BITS as usize).enumerate() {
            if target.is_some() {
                mask |= 1 << axis;
            }
        }
        Self { seq, at, mask }
    }

    fn live_on_mask(&self, rx: &Shared, session: u64, writer: u64, now: Instant) -> u64 {
        if rx.incompatible {
            return 0;
        }
        let Some(at) = rx.received_at else { return 0 };
        if at <= self.at || at > now || now - at > SIM_FEEDBACK_STALE {
            return 0;
        }
        rx.latest.as_ref().filter(|state| {
            state.session == session
                && state.writer_id == writer
                && state.applied_seq == self.seq
                && state.enabled
        }).map_or(0, |_| self.mask)
    }
}

impl SimArmDriver {
    pub(super) fn sim_startup_hold_on_mask(&self) -> u64 {
        let Some(tx) = &self.startup_hold_tx else { return 0 };
        self.shared.try_lock().ok().map_or(0, |rx| {
            tx.live_on_mask(&rx, self.writer_session, self.writer_id, Instant::now())
        })
    }

    pub(super) fn sim_startup_probe(
        &mut self,
        deadline: Instant,
        out: &mut [AxisProbe],
    ) -> ProbeReport {
        self.startup_hold_modes.fill(None);
        let started = Instant::now();
        if self.release.is_some() || self.startup_reprobe_since.is_some() {
            out.fill(AxisProbe::Unknown);
            return failed(ProbeFailure::Incomplete);
        }
        if started >= deadline {
            out.fill(AxisProbe::Unknown);
            return failed(ProbeFailure::Deadline);
        }
        loop {
            if let Some(report) = self.sim_probe_step(started, deadline, out, true) {
                return report;
            }
            std::thread::sleep(
                deadline
                    .saturating_duration_since(Instant::now())
                    .min(Duration::from_millis(1)),
            );
        }
    }

    pub(super) fn sim_startup_reprobe_step(
        &mut self,
        out: &mut [AxisProbe],
    ) -> Option<ProbeReport> {
        if self.release.is_none() {
            self.startup_reprobe_since = None;
            out.fill(AxisProbe::Unknown);
            return Some(failed(ProbeFailure::Incomplete));
        }
        let started = *self.startup_reprobe_since.get_or_insert_with(Instant::now);
        let report = self.sim_probe_step(started, started + SIM_FEEDBACK_STALE, out, false);
        if report.is_some() {
            self.startup_reprobe_since = None;
        }
        report
    }

    fn sim_probe_step(
        &mut self,
        started: Instant,
        deadline: Instant,
        out: &mut [AxisProbe],
        readback_modes: bool,
    ) -> Option<ProbeReport> {
        out.fill(AxisProbe::Unknown);
        if self.dof == 0 || out.len() < self.dof {
            return Some(failed(ProbeFailure::Incomplete));
        }
        let out = &mut out[..self.dof];
        out.fill(AxisProbe::Silent);
        let rx = match self.shared.try_lock() {
            Ok(rx) => rx,
            Err(TryLockError::WouldBlock) if Instant::now() < deadline => return None,
            Err(TryLockError::WouldBlock) => return Some(failed(ProbeFailure::Incomplete)),
            Err(TryLockError::Poisoned(_)) => return Some(failed(ProbeFailure::Transport)),
        };
        if rx.incompatible {
            return Some(failed(ProbeFailure::Transport));
        }
        let report = snapshot_into(&rx, started, deadline, Instant::now(), out)?;
        if readback_modes && report.rx != 0 {
            let state = rx.latest.as_ref().expect("survey read the snapshot under this guard");
            if state.enabled && state.session == self.writer_session && state.writer_id == self.writer_id {
                copy_hold_modes(&state.modes, &mut self.startup_hold_modes, out);
            }
        }
        Some(report)
    }
}

fn copy_hold_modes(reported: &[SimMode], candidates: &mut [Option<JointMode>], axes: &mut [AxisProbe]) {
    for ((mode, candidate), axis) in reported.iter().zip(candidates).zip(axes) {
        *candidate = Some(match mode {
            SimMode::PosVel => JointMode::Position,
            SimMode::Mit => JointMode::Mit,
        });
        if let AxisProbe::Answered { mode: verified, .. } = axis {
            *verified = Some(*mode as u8);
        }
    }
}

// The RX thread validates and publishes whole v2 packets in receive order, with
// the receipt timestamp and all axes under one mutex. Both the hello and RX
// paths run decode_state, which rejects missing and non-finite axis positions.
// The watermark excludes old packets even if their decoding finished after
// entry. Telemetry from the connected simulator needs no local enable command.
fn snapshot_into(
    rx: &Shared,
    started: Instant,
    deadline: Instant,
    now: Instant,
    out: &mut [AxisProbe],
) -> Option<ProbeReport> {
    if now >= deadline {
        return Some(ProbeReport::PASSIVE);
    }
    let (state, at) = (rx.latest.as_ref()?, rx.received_at?);
    if at <= started || at > now || now - at > SIM_FEEDBACK_STALE {
        return None;
    }
    out.fill(AxisProbe::Answered {
        torque: if state.enabled {
            TorqueReg::On
        } else {
            TorqueReg::Off
        },
        fault: None,
        mode: None,
        position_fresh: true,
        at,
    });
    Some(ProbeReport {
        rx: 1,
        ..ProbeReport::PASSIVE
    })
}

fn failed(failure: ProbeFailure) -> ProbeReport {
    ProbeReport {
        complete: false,
        failure: Some(failure),
        ..ProbeReport::PASSIVE
    }
}

#[cfg(test)]
#[path = "startup_probe_tests.rs"]
mod tests;
