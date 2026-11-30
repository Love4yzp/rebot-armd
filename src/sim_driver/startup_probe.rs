use super::{SIM_FEEDBACK_STALE, Shared, SimArmDriver};
use crate::driver::rt_contract::{AxisProbe, ProbeFailure, ProbeReport, TorqueReg};
use std::sync::TryLockError;
use std::time::{Duration, Instant};

impl SimArmDriver {
    pub(super) fn sim_startup_probe(
        &mut self,
        deadline: Instant,
        out: &mut [AxisProbe],
    ) -> ProbeReport {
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
            if let Some(report) = self.sim_probe_step(started, deadline, out) {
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
        let report = self.sim_probe_step(started, started + SIM_FEEDBACK_STALE, out);
        if report.is_some() {
            self.startup_reprobe_since = None;
        }
        report
    }

    fn sim_probe_step(
        &self,
        started: Instant,
        deadline: Instant,
        out: &mut [AxisProbe],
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
        snapshot_into(&rx, started, deadline, Instant::now(), out)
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
