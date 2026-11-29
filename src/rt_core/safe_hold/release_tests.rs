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
    Begin,
    Read,
    FeedbackAges,
    End,
}

struct ReleaseProbe {
    now: Instant,
    active: Option<ReleaseIo>,
    panic_at: Option<Callback>,
    events: std::cell::RefCell<Vec<Callback>>,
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
        self.now
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }

    fn read_joint_states_safe_hold(
        &mut self,
        _: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.callback(Callback::Read);
        Ok((0, false))
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        self.callback(Callback::FeedbackAges);
        out.fill(None);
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
        now,
        active: None,
        panic_at: None,
        events: std::cell::RefCell::new(Vec::new()),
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
