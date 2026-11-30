use super::{SafeHoldBuffers, SafeHoldControl};
use crate::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds,
    StopOutput, TorqueEvidence,
};
use crate::driver::{ArmDriver, ArmDriverError, JointTarget};
use crate::model::{ArmConfig, JointState};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Callback {
    Clock,
    Begin,
    Read,
    FeedbackAges,
    ThermalDisable,
    Hold,
    StartupPoll { unheld: u64, eligible: u64 },
    PostOutput,
    End,
}

struct ReleaseProbe {
    now: Instant,
    fresh_feedback: bool,
    active: Option<ReleaseIo>,
    panic_at: Option<Callback>,
    record_post_output: bool,
    tail_allowance: Option<(u16, u16)>,
    tail_cutoff: Option<Instant>,
    stop_on_feedback: Option<crate::rt_core::urgent::StopRequests>,
    clock_panics_after_begin: bool,
    stop_on_thermal_disable: Option<crate::rt_core::urgent::StopRequests>,
    events: std::cell::RefCell<Vec<Callback>>,
    startup_on_after_reads: Option<usize>,
    before_hold_flush: Option<Box<dyn FnMut() -> crate::driver::HoldPassReport + Send>>,
}

impl ReleaseProbe {
    fn callback(&self, callback: Callback) {
        assert!(self.active.is_some());
        self.events.borrow_mut().push(callback);
        if self.panic_at == Some(callback) {
            std::panic::panic_any(callback);
        }
    }
}

impl ArmDriver for ReleaseProbe {
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        unreachable!()
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        unreachable!()
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        unreachable!()
    }

    fn clock_now(&self) -> Instant {
        if self.clock_panics_after_begin && self.active.is_some() {
            std::panic::panic_any(Callback::Clock);
        }
        self.now
    }

    fn set_tx_release_deadline(&mut self, cutoff: Option<Instant>) {
        self.tail_cutoff = cutoff;
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }

    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.callback(Callback::Read);
        if let Some(stop) = self.stop_on_feedback.take() {
            stop.request();
        }
        if self.fresh_feedback {
            out[0].position = 0.25;
        }
        Ok((0, false))
    }

    fn is_feedback_valid(&self) -> bool {
        self.fresh_feedback
    }

    fn feedback_all_within(&self, _: usize, _: Duration) -> bool {
        self.fresh_feedback
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        self.callback(Callback::FeedbackAges);
        out.fill(self.fresh_feedback.then_some(Duration::ZERO));
    }

    fn write_measured_hold_masked(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<crate::driver::HoldPassReport, ArmDriverError> {
        assert_eq!(mask, 1);
        assert_eq!(targets[0].position, 0.25);
        self.callback(Callback::Hold);
        Ok(self.before_hold_flush.as_mut().map_or_else(
            || crate::driver::HoldPassReport::empty(targets.len()),
            |flush| flush(),
        ))
    }

    fn begin_disable_torque_budgeted(
        &mut self,
        _: crate::driver::DisableKind,
        _: u16,
    ) -> Result<crate::driver::TorqueProgress, ArmDriverError> {
        self.callback(Callback::ThermalDisable);
        self.stop_on_thermal_disable.as_ref().unwrap().request();
        Ok(crate::driver::TorqueProgress::Done(
            crate::driver::TorqueOutcome::Confirmed,
        ))
    }

    fn is_hardware_disarmed_confirmed(&self) -> bool {
        self.record_post_output
    }
}

impl RtDriverExt for ReleaseProbe {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: 3,
            max_rx_per_release: 3,
            worst_unit_time: Duration::from_millis(1),
            stall_limit: Duration::from_millis(100),
            axis_watchdog: None,
            evidence_reads_required: 1,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }

    fn startup_hold_on_mask(&self) -> u64 {
        let reads = self.events.borrow().iter().filter(|&&call| call == Callback::Read).count();
        u64::from(self.startup_on_after_reads.is_some_and(|required| reads >= required))
    }

    fn poll_startup_hold(&mut self, unheld: u64, eligible: u64, _: Instant) -> u64 {
        self.callback(Callback::StartupPoll { unheld, eligible });
        eligible & unheld
    }

    fn begin_release(&mut self, io: ReleaseIo) {
        assert!(self.active.replace(io).is_none());
        self.callback(Callback::Begin);
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        self.events.borrow_mut().push(Callback::End);
        assert!(self.active.take().is_some());
        ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: true,
        }
    }

    fn service_post_output(&mut self) -> Result<(), ArmDriverError> {
        if self.record_post_output {
            self.callback(Callback::PostOutput);
            return Err(ArmDriverError::ProtocolStatic(
                "post-output fixture failure",
            ));
        }
        Ok(())
    }

    fn tighten_release_allowance(&mut self, rx: u16, tx: u16) -> bool {
        self.tail_allowance = Some((rx, tx));
        true
    }

    fn torque_evidence_into(&self, _: &mut [TorqueEvidence]) -> usize {
        0
    }

    fn write_stop_hold(&mut self, _: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        unreachable!()
    }
}

#[test]
fn adapter_release_closes_once_on_unwind_and_next_safe_hold_tick() {
    use Callback::*;
    let period = Duration::from_millis(20);
    let now = Instant::now();
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    let control = SafeHoldControl::new();
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: std::cell::RefCell::new(Vec::new()),
        startup_on_after_reads: None,
        before_hold_flush: None,
    };

    hold.step_driver(&mut driver, &control, now, &mut || now);
    assert_eq!(control.ticks(), 1);
    assert!(driver.events.get_mut().is_empty());

    for (panic_at, expected) in [
        (Begin, &[Begin, End][..]),
        (Read, &[Begin, Read, End]),
        (FeedbackAges, &[Begin, Read, FeedbackAges, End]),
    ] {
        driver.panic_at = Some(panic_at);
        let panic = catch_unwind(AssertUnwindSafe(|| {
            hold.step_driver(&mut driver, &control, now + period, &mut || now);
        }))
        .unwrap_err();
        assert_eq!(panic.downcast_ref::<Callback>(), Some(&panic_at));
        assert_eq!(driver.events.get_mut().as_slice(), expected);
        assert!(driver.active.is_none());
        assert_eq!(control.ticks(), 1);
        driver.events.get_mut().clear();
    }

    driver.panic_at = None;
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(
        driver.events.get_mut().as_slice(),
        &[Begin, Read, FeedbackAges, End]
    );
    assert!(driver.active.is_none());
    assert_eq!(control.ticks(), 2);
}

#[test]
fn safe_hold_unwind_services_begun_release_with_zero_io_before_end() {
    use Callback::*;
    let now = Instant::now();
    let period = Duration::from_millis(20);
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    let control = SafeHoldControl::new();
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: Some(Read),
        record_post_output: true,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: None,
    };
    let panic = catch_unwind(AssertUnwindSafe(|| {
        hold.step_driver(&mut driver, &control, now + period, &mut || now);
    }))
    .unwrap_err();
    assert_eq!(panic.downcast_ref::<Callback>(), Some(&Read));
    assert_eq!(driver.events.get_mut().as_slice(), &[Begin, Read, PostOutput, End]);
    assert_eq!(driver.tail_allowance, Some((0, 0)));
    assert_eq!(driver.tail_cutoff, Some(now));
    assert!(driver.active.is_none());
}

#[test]
fn safe_hold_unwind_uses_the_release_clock_sample_if_the_driver_clock_panics() {
    use Callback::*;
    let now = Instant::now();
    let period = Duration::from_millis(20);
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    let control = SafeHoldControl::new();
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: None,
        record_post_output: true,
        tail_allowance: None,
        tail_cutoff: None,
        stop_on_feedback: None,
        clock_panics_after_begin: true,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: None,
    };

    let panic = catch_unwind(AssertUnwindSafe(|| {
        hold.step_driver(&mut driver, &control, now + period, &mut || now);
    }))
    .unwrap_err();
    assert_eq!(panic.downcast_ref::<Callback>(), Some(&Clock));
    assert_eq!(
        driver.events.get_mut().as_slice(),
        &[Begin, Read, FeedbackAges, PostOutput, End],
    );
    assert_eq!(driver.tail_allowance, Some((0, 0)));
    assert_eq!(driver.tail_cutoff, Some(now));
    assert!(driver.active.is_none());
}

#[test]
fn hang_invalidates_hold_evidence_until_a_successful_release_publication() {
    use crate::driver::{HoldPassReport, JointHoldStatus};
    use crate::panic_coord::InternalFaultLane;
    use crate::rt_core::urgent::EstopState;
    use crate::rt_core::writer_monitor::Phase;

    let now = Instant::now();
    let period = Duration::from_millis(20);
    let config = ArmConfig {
        dof: 1,
        ..ArmConfig::default()
    };
    let mut hold = SafeHoldBuffers::from_config(&config, period);
    let control = SafeHoldControl::new();
    control.progress.configure(period);
    control.progress.enter(Phase::SafeHold);
    assert!(control.progress.trip_current_phase_for_test(
        &EstopState::new(),
        &InternalFaultLane::default(),
    ));
    let mut driver = ReleaseProbe {
        now,
        fresh_feedback: true,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: true,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: Some(Box::new(|| {
            let mut report = HoldPassReport::empty(1);
            report.sent_any = true;
            report.joint_status[0] = JointHoldStatus::Held;
            report
        })),
    };

    let panic = catch_unwind(AssertUnwindSafe(|| {
        hold.step_driver(&mut driver, &control, now + period, &mut || now);
    }))
    .unwrap_err();
    assert_eq!(panic.downcast_ref::<Callback>(), Some(&Callback::Clock));
    assert_eq!(control.hold_tx_count(), 1);
    assert!(control.endpoint.latest().is_none());
    assert!(!control.writer_hung());
    assert!(control.holding_unconfirmed());

    driver.clock_panics_after_begin = false;
    driver.record_post_output = true;
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().held_mask, 1);
    assert_eq!(control.hold_tx_count(), 2);
    assert!(control.holding_unconfirmed());

    driver.record_post_output = false;
    control.endpoint.with_spare_slots_pinned(|| {
        hold.step_driver(&mut driver, &control, now + period, &mut || now);
    });
    assert_eq!(control.endpoint.latest().unwrap().tick, 1);
    assert_eq!(control.hold_tx_count(), 3);
    assert!(control.holding_unconfirmed());

    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    let sample = control.endpoint.latest().unwrap();
    assert_eq!(sample.tick, 3);
    assert_eq!(sample.held_mask, 1);
    assert!(sample.feedback_valid);
    assert_eq!(control.hold_tx_count(), 4);
    assert!(!control.holding_unconfirmed());
}

#[test]
fn startup_hold_reports_only_fresh_output_and_invalidates_skipped_release() {
    use crate::driver::{HoldPassReport, JointHoldStatus};

    let now = Instant::now();
    let period = Duration::from_millis(20);
    let config = ArmConfig { dof: 1, ..ArmConfig::default() };
    for (status, expected_held) in [
        (JointHoldStatus::Held, 1),
        (JointHoldStatus::HeldStaleTarget, 0),
    ] {
        let mut hold = SafeHoldBuffers::from_config(&config, period);
        let control = SafeHoldControl::new();
        hold.restrict_startup_hold(&control, 1);
        assert_eq!(control.unheld_axis_mask(), 1);
        assert!(control.holding_unconfirmed());
        let mut driver = ReleaseProbe {
            now,
            fresh_feedback: true,
            active: None,
            panic_at: None,
            record_post_output: false,
            tail_allowance: None,
            tail_cutoff: None,
            clock_panics_after_begin: false,
            stop_on_feedback: None,
            stop_on_thermal_disable: None,
            events: Default::default(),
            startup_on_after_reads: None,
            before_hold_flush: Some(Box::new(move || {
                let mut report = HoldPassReport::empty(1);
                report.sent_any = true;
                report.joint_status[0] = status;
                report
            })),
        };
        hold.step_driver(&mut driver, &control, now + period, &mut || now);
        assert_eq!(control.unheld_axis_mask(), 1 ^ expected_held);
        assert_eq!(control.holding_unconfirmed(), expected_held == 0);
        assert_eq!(control.hold_tx_count(), 1);

        driver.events.get_mut().clear();
        hold.step_driver(&mut driver, &control, now, &mut || now);
        assert!(driver.events.get_mut().is_empty());
        assert_eq!(control.unheld_axis_mask(), 1);
        assert!(control.holding_unconfirmed());
    }
}

#[test]
fn startup_hold_retains_final_rx_witness_without_polling() {
    use crate::driver::{HoldPassReport, JointHoldStatus};

    let now = Instant::now();
    let period = Duration::from_millis(20);
    let config = ArmConfig { dof: 1, ..ArmConfig::default() };
    let mut hold = SafeHoldBuffers::from_config(&config, period);
    let control = SafeHoldControl::new();
    hold.restrict_startup_hold(&control, 1);
    let mut hold_passes = 0;
    let mut driver = ReleaseProbe {
        now,
        fresh_feedback: true,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        stop_on_feedback: None,
        clock_panics_after_begin: false,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: Some(3),
        before_hold_flush: Some(Box::new(move || {
            let mut report = HoldPassReport::empty(1);
            hold_passes += 1;
            if hold_passes == 2 {
                report.outcome = crate::driver::TxBatchOutcome::Deferred { pending: 1 };
                report.joint_status[0] = JointHoldStatus::Queued;
            } else {
                report.sent_any = true;
                report.joint_status[0] = JointHoldStatus::Held;
            }
            report
        })),
    };

    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.hold_tx_count(), 1);
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.hold_tx_count(), 1);
    assert_eq!(control.unheld_axis_mask(), 1);
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.hold_tx_count(), 1);
    assert_eq!(control.unheld_axis_mask(), 1);
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.hold_tx_count(), 2);
    assert_eq!(control.unheld_axis_mask(), 0);
    assert!(!driver.events.borrow().iter().any(|call| matches!(call, Callback::StartupPoll { .. })));
}

#[test]
fn startup_hold_polls_when_position_expires_at_the_tx_gate() {
    use crate::driver::{HoldPassReport, JointHoldStatus};
    let now = Instant::now();
    let period = Duration::from_millis(20);
    let config = ArmConfig { dof: 1, ..ArmConfig::default() };
    let mut hold = SafeHoldBuffers::from_config(&config, period);
    let control = SafeHoldControl::new();
    hold.restrict_startup_hold(&control, 1);
    let mut driver = ReleaseProbe {
        now,
        fresh_feedback: true,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: Some(Box::new(|| {
            let mut report = HoldPassReport::empty(1);
            report.joint_status[0] = JointHoldStatus::UnheldNoFreshFeedback;
            report
        })),
    };

    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.hold_tx_count(), 0);
    assert_eq!(control.unheld_axis_mask(), 1);
    assert_eq!(hold.startup_hold_mask, Some(1));
    let events = driver.events.borrow();
    assert!(events.windows(2).any(|pair| pair == [
        Callback::Hold, Callback::StartupPoll { unheld: 1, eligible: 1 },
    ]));
}

#[test]
fn safe_hold_hook_has_no_io_after_acknowledging_a_stop_during_feedback() {
    use Callback::*;
    let now = Instant::now();
    let period = Duration::from_millis(20);
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    let control = SafeHoldControl::new();
    let stops = crate::rt_core::urgent::StopRequests::default();
    hold.attach_stop_mirrors(Default::default(), Default::default(), Some(stops.clone()));
    hold.last_fresh_positions[0] = Some(0.25);
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: None,
        record_post_output: true,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: Some(stops.clone()),
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: None,
    };

    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(stops.applied(), 1);
    assert!(!stops.pending());
    assert_eq!(driver.tail_allowance, Some((0, 0)));
    assert_eq!(driver.tail_cutoff, Some(now));
    assert_eq!(
        driver.events.get_mut().as_slice(),
        &[Begin, Read, FeedbackAges, Hold, PostOutput, End],
    );

    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(driver.tail_allowance, Some((3, 3)));
    assert!(driver.tail_cutoff.is_some_and(|cutoff| cutoff > now));
}

#[test]
fn safe_hold_services_post_output_once_on_idle_and_thermal_ticks() {
    use std::sync::atomic::Ordering;
    use Callback::*;
    let now = Instant::now();
    let period = Duration::from_millis(20);
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    let control = SafeHoldControl::new();
    let stops = crate::rt_core::urgent::StopRequests::default();
    hold.attach_stop_mirrors(Default::default(), Default::default(), Some(stops.clone()));
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: None,
        record_post_output: true,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: Some(stops),
        events: std::cell::RefCell::new(Vec::new()),
        startup_on_after_reads: None,
        before_hold_flush: None,
    };

    hold.step_driver(&mut driver, &control, now, &mut || now);
    assert!(driver.events.get_mut().is_empty());

    for (thermal, expected, allowance) in [
        (
            false,
            &[Begin, Read, FeedbackAges, PostOutput, End][..],
            (3, 3),
        ),
        (
            true,
            &[Begin, Read, FeedbackAges, ThermalDisable, PostOutput, End][..],
            (0, 0),
        ),
    ] {
        control.thermal_tripped.store(thermal, Ordering::Release);
        control.holding_unconfirmed.store(false, Ordering::Release);
        hold.step_driver(&mut driver, &control, now + period, &mut || now);
        assert_eq!(driver.events.get_mut().as_slice(), expected);
        assert_eq!(driver.tail_allowance, Some(allowance));
        assert!(control.holding_unconfirmed());
        assert!(driver.active.is_none());
        driver.events.get_mut().clear();
    }
}

#[test]
fn looping_safe_hold_stops_preserve_every_flush_and_the_watchdog() {
    use crate::driver::{HoldPassReport, JointHoldStatus, TxBatchOutcome};
    use crate::rt_core::urgent::{EstopGate, EstopState, StopRequests};
    use crate::supervisor::SafeHoldStopReceipts;
    use std::sync::{Arc, Mutex};
    use std::sync::atomic::AtomicU64;

    let period = Duration::from_millis(20);
    let initial = Instant::now();
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    hold.last_fresh_positions[0] = Some(0.25);
    let control = Arc::new(SafeHoldControl::new());
    let owner_stops = StopRequests::new();
    let estop = Arc::new(EstopState::default());
    let applied = Arc::new(AtomicU64::new(0));
    let gate = EstopGate::from_state(estop.clone(), applied.clone())
        .with_stops(owner_stops.clone())
        .with_owner_stop_gen(Arc::new(AtomicU64::new(19)));
    hold.attach_stop_mirrors(estop, applied, Some(owner_stops));

    let client = Arc::new(SafeHoldStopReceipts::default());
    let now = Arc::new(Mutex::new(initial));
    let last_tx = Arc::new(Mutex::new(initial));
    let flush = {
        let (client, now, last_tx) = (client.clone(), now.clone(), last_tx.clone());
        let control = control.clone();
        move || {
            // This callback runs after the writer's acknowledge step, immediately before flush.
            let queued_stamp = gate.generations();
            let receipt = client.request(&control);
            for _ in 0..8 {
                assert_eq!(client.request(&control), receipt);
            }
            let mut report = HoldPassReport::empty(1);
            if gate.pending() || gate.generations() != queued_stamp {
                report.outcome = TxBatchOutcome::Deferred { pending: 1 };
                return report;
            }
            let at = *now.lock().unwrap();
            let mut last_tx = last_tx.lock().unwrap();
            assert!(at.duration_since(*last_tx) < Duration::from_millis(100));
            *last_tx = at;
            report.sent_any = true;
            report.joint_status[0] = JointHoldStatus::Held;
            report
        }
    };
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now: initial,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: Some(Box::new(flush)),
    };

    for tick in 1..=25 {
        let at = initial + period * tick;
        *now.lock().unwrap() = at;
        driver.now = at;
        hold.step_driver(&mut driver, &control, at + period, &mut || at);
        assert_eq!(control.hold_tx_count(), u64::from(tick));
        assert_eq!(*last_tx.lock().unwrap(), at);
        assert_eq!(control.endpoint.latest().unwrap().stop_applied, u64::from(tick / 2));
        assert_eq!(control.endpoint.stops.current(), u64::from(tick.div_ceil(2)));
        assert_eq!(driver.tail_allowance, Some((3, 3)));
    }
}

#[test]
fn safe_hold_estop_ack_requires_hold_progress_and_excludes_late_requests() {
    use crate::driver::{HoldPassReport, JointHoldStatus, TxBatchOutcome};
    use crate::rt_core::urgent::EstopState;
    use std::sync::Arc;

    let now = Instant::now();
    let period = Duration::from_millis(20);
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    let control = SafeHoldControl::new();
    let estop = Arc::new(EstopState::default());
    hold.attach_stop_mirrors(estop.clone(), Default::default(), None);
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: None,
    };

    assert_eq!(estop.request_and_latch(), 1);
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 0);
    hold.last_fresh_positions[0] = Some(0.25);
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 0);

    driver.before_hold_flush = Some(Box::new(|| {
        let mut report = HoldPassReport::empty(1);
        report.joint_status[0] = JointHoldStatus::HeldStaleTarget;
        report
    }));
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 0);

    // J7 can emit while no arm axis transmits. That does not acknowledge the
    // arm's E-stop.
    hold.gripper_index = Some(0);
    driver.before_hold_flush = Some(Box::new(|| {
        let mut report = HoldPassReport::empty(2);
        report.sent_any = true;
        report.joint_status[0] = JointHoldStatus::Held;
        report.joint_status[1] = JointHoldStatus::UnheldNoVerifiedMode;
        report
    }));
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 0);
    hold.gripper_index = None;

    let requested = estop.clone();
    driver.before_hold_flush = Some(Box::new(move || {
        assert_eq!(requested.request_and_latch(), 2);
        let mut report = HoldPassReport::empty(1);
        report.sent_any = true;
        report.joint_status[0] = JointHoldStatus::Held;
        report
    }));
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 1);

    driver.before_hold_flush = Some(Box::new(|| {
        let mut report = HoldPassReport::empty(1);
        report.sent_any = true;
        report.joint_status[0] = JointHoldStatus::Held;
        report.outcome = TxBatchOutcome::Deferred { pending: 1 };
        report
    }));
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 1);

    driver.before_hold_flush = Some(Box::new(|| {
        let mut report = HoldPassReport::empty(1);
        report.sent_any = true;
        report.joint_status[0] = JointHoldStatus::Held;
        report
    }));
    hold.step_driver(&mut driver, &control, now + period, &mut || now);
    assert_eq!(control.endpoint.latest().unwrap().estop_applied, 2);
}

#[test]
fn estop_flood_after_hold_is_stamped_preserves_every_tick_and_acknowledges_each_request() {
    use crate::driver::{HoldPassReport, JointHoldStatus, TxBatchOutcome};
    use crate::rt_core::urgent::{EstopGate, EstopState};
    use std::sync::Arc;

    let now = Instant::now();
    let period = Duration::from_millis(20);
    let mut hold = SafeHoldBuffers::from_config(&ArmConfig::default(), period);
    hold.last_fresh_positions[0] = Some(0.25);
    let control = SafeHoldControl::new();
    let estop = Arc::new(EstopState::default());
    let applied = Arc::<std::sync::atomic::AtomicU64>::default();
    let gate = EstopGate::from_state(estop.clone(), applied.clone());
    hold.attach_stop_mirrors(estop.clone(), applied, None);
    let requests = estop.clone();
    let mut driver = ReleaseProbe {
        fresh_feedback: false,
        now,
        active: None,
        panic_at: None,
        record_post_output: false,
        tail_allowance: None,
        tail_cutoff: None,
        clock_panics_after_begin: false,
        stop_on_feedback: None,
        stop_on_thermal_disable: None,
        events: Default::default(),
        startup_on_after_reads: None,
        before_hold_flush: Some(Box::new(move || {
            let stamp = gate.generations();
            for _ in 0..8 {
                requests.request_and_latch();
            }
            let mut report = HoldPassReport::empty(1);
            if gate.pending() || gate.generations() != stamp {
                report.outcome = TxBatchOutcome::Deferred { pending: 1 };
            } else {
                report.sent_any = true;
                report.joint_status[0] = JointHoldStatus::Held;
            }
            report
        })),
    };
    for tick in 1..=26 {
        if tick == 26 {
            driver.before_hold_flush = Some(Box::new(|| {
                let mut report = HoldPassReport::empty(1);
                report.sent_any = true;
                report.joint_status[0] = JointHoldStatus::Held;
                report
            }));
        }
        let at = now + period * tick;
        driver.now = at;
        hold.step_driver(&mut driver, &control, at + period, &mut || at);
        assert_eq!(control.hold_tx_count(), u64::from(tick));
        assert_eq!(driver.tail_allowance, Some((3, 3)));
        assert!(estop.is_latched());
        assert_eq!(control.endpoint.latest().unwrap().estop_applied, u64::from(tick - 1) * 8);
    }
    assert_eq!(estop.requested_count(), 200);
}
