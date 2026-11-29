use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};
use std::sync::Arc;
use std::time::{Duration, Instant};

use super::Probe;
use crate::driver::rt_contract::{
    ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds, StopOutput, TorqueEvidence,
};
use crate::driver::{ArmDriver, ArmDriverError, EnableState, JointTarget};
use crate::model::JointState;
use crate::rt_core::executor::{in_rt_release, ExecutorConfig};
use crate::{ArmConfig, ArmSupervisor};

#[derive(Default)]
struct Calls {
    fired: AtomicBool,
    begin: AtomicUsize,
    end: AtomicUsize,
}

struct UnwindDriver {
    calls: Arc<Calls>,
    before_begin: bool,
    active: Option<bool>,
}

impl ArmDriver for UnwindDriver {
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState::default(); 7])
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn enable_state(&self) -> EnableState {
        EnableState::Disabled
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn clock_now(&self) -> Instant {
        if self.before_begin && in_rt_release() && !self.calls.fired.swap(true, Relaxed) {
            panic!("injected clock unwind before adapter begin");
        }
        Instant::now()
    }

    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }

    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }
}

impl RtDriverExt for UnwindDriver {
    fn rt_io_bounds(&self) -> RtIoBounds {
        Probe::ready().rt_io_bounds()
    }

    fn begin_release(&mut self, io: ReleaseIo) {
        // Panic teardown can subsequently run a detached SAFE-HOLD tick.
        let executor_release = io.release_seq >> 63 == 0;
        assert!(self.active.replace(executor_release).is_none());
        if executor_release {
            self.calls.begin.fetch_add(1, Relaxed);
            if !self.calls.fired.swap(true, Relaxed) {
                panic!("injected unwind after adapter entered");
            }
        }
    }

    fn end_release(&mut self) -> ReleaseIoUsed {
        let active = self.active.take();
        if active != Some(false) {
            self.calls.end.fetch_add(1, Relaxed);
        }
        assert!(active.is_some());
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
        unreachable!("disarmed writer does not hold")
    }
}

async fn unwind_writer(before_begin: bool, expected: usize) {
    let calls = Arc::new(Calls::default());
    let sup = ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(UnwindDriver {
        calls: calls.clone(),
        before_begin,
        active: None,
    }));
    let writer = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(2);
    while !calls.fired.load(Relaxed) && Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
    tokio::task::spawn_blocking(move || writer.stop_and_join())
        .await
        .unwrap();
    assert!(calls.fired.load(Relaxed));
    assert_eq!(calls.begin.load(Relaxed), expected);
    assert_eq!(calls.end.load(Relaxed), expected);
}

#[tokio::test]
async fn writer_does_not_end_adapter_when_clock_panics_before_begin() {
    unwind_writer(true, 0).await;
}

#[tokio::test]
async fn writer_ends_adapter_once_when_begin_callback_unwinds() {
    unwind_writer(false, 1).await;
}
