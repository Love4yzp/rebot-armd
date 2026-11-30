use super::*;
use crate::driver::rt_contract::{
    ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, RtDriverExt, RtIoBounds, StopOutput,
    TorqueEvidence,
};
use crate::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, HoldPassReport, JointHoldStatus, JointTarget,
};
use crate::model::{ArmConfig, JointState};
use crate::rt_core::executor::{EstopWait, ExecutorConfig, PanicPolicy, PersistTestHooks};
use std::sync::Mutex;

#[test]
fn safe_hold_entry_finishes_pending_park_action_as_stopped() {
    for deferred_handback in [false, true] {
        let mut core = SupervisorInner::new(ArmConfig::default());
        let id = core.begin_action("park", None);
        if deferred_handback {
            core.mit.deferred_park_off_owner = true;
            core.mit.park_after_hand_back = true;
            core.mit.deferred_park_action = Some(id);
        } else {
            core.park_continuation = Some(ParkContinuation {
                action_id: id,
                phase: ParkContinuationPhase::ReadyForPlan,
                broker: None,
                epoch: core.safety.epoch_id(),
                stop_gen: 0,
                lease_gen: None,
                workspace_revision: core.workspace_revision,
                motion_config_revision: core.motion_config_revision,
                deadline: Instant::now() + Duration::from_secs(1),
            });
        }
        assert!(core.last_action.as_ref().unwrap().is_running());

        core.on_safe_hold_enter("SAFE_HOLD");

        assert!(core.park_continuation().is_none());
        assert!(core.mit.deferred_park_action.is_none());
        assert!(!core.mit.deferred_park_off_owner);
        assert!(!core.mit.park_after_hand_back);
        let action = core.last_action.as_ref().unwrap();
        assert_eq!(action.id, id);
        assert_eq!(action.state, "cancelled");
        assert_eq!(action.code.as_ref().unwrap().as_str(), "STOPPED");
        assert!(action.finished_at.is_some());
    }
}

struct HoldFixture {
    dof: usize,
    enabled: bool,
    position_inhibit_mask: u64,
}

impl RtDriverExt for HoldFixture {
    fn position_inhibit_mask(&self) -> u64 {
        self.position_inhibit_mask
    }

    fn startup_probe(
        &mut self,
        _: Instant,
        out: &mut [crate::driver::rt_contract::AxisProbe],
    ) -> crate::driver::rt_contract::ProbeReport {
        crate::driver::rt_contract::testing::disarmed_probe(out)
    }

    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::CanFrame,
            max_tx_per_release: self.dof as u16,
            max_rx_per_release: 1,
            worst_unit_time: Duration::from_nanos(1),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(100),
            evidence_reads_required: 1,
            exempt_tx: [Default::default(); ExemptTxClass::COUNT],
        }
    }

    fn begin_release(&mut self, _: ReleaseIo) {}

    fn end_release(&mut self) -> ReleaseIoUsed {
        ReleaseIoUsed {
            rx: 0,
            tx: 0,
            rx_drained: true,
        }
    }

    fn torque_evidence_into(&self, _: &mut [TorqueEvidence]) -> usize {
        0
    }

    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        self.write_joint_targets(hold)?;
        Ok(StopOutput::Sent {
            mask: (1 << hold.len()) - 1,
        })
    }
}

impl ArmDriver for HoldFixture {
    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        Some(self)
    }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        Some(self)
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            enable_feedback: true,
            ..Default::default()
        }
    }

    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(vec![JointState::default(); self.dof])
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        out.clear();
        out.resize(self.dof, JointState::default());
        Some(())
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.resize(self.dof, Some(Duration::ZERO));
        out.fill(Some(Duration::ZERO));
    }

    fn feedback_all_within(&self, dof: usize, _: Duration) -> bool {
        dof == self.dof
    }

    fn read_joint_states_safe_hold(
        &mut self,
        out: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        out.resize(self.dof, JointState::default());
        Ok((1, false))
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        Ok(())
    }

    fn write_measured_hold_masked(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<HoldPassReport, ArmDriverError> {
        let mut report = HoldPassReport::empty(targets.len());
        for (axis, status) in report.joint_status.iter_mut().take(report.dof).enumerate() {
            if mask & (1 << axis) != 0 {
                *status = JointHoldStatus::Held;
                report.sent_any = true;
            }
        }
        Ok(report)
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.enabled = enabled;
        Ok(())
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn concurrent_estop_waiters_follow_real_executor_safe_hold_entry() {
    let config = ArmConfig::default();
    let driver = HoldFixture {
        dof: config.dof,
        enabled: false,
        position_inhibit_mask: 0,
    };
    let supervisor = Arc::new(ArmSupervisor::new(config).with_driver(Box::new(driver)));
    supervisor.set_lease_enabled(false).await;
    let pause_next = Arc::new(AtomicBool::new(false));
    let tail_panic = Arc::new(AtomicBool::new(false));
    let entered = Arc::new(tokio::sync::Notify::new());
    let (resume_tx, resume_rx) = std::sync::mpsc::channel();
    let resume_rx = Mutex::new(resume_rx);
    let mut config = ExecutorConfig::for_tests(Duration::from_millis(20));
    config.panic_policy = PanicPolicy::StopExecutor;
    let handle = supervisor
        .start_executor_with_hooks(
            config,
            PersistTestHooks {
                after_release_ledger: Some(Arc::new({
                    let pause_next = Arc::clone(&pause_next);
                    let entered = Arc::clone(&entered);
                    move |_, _| {
                        if pause_next.swap(false, Ordering::AcqRel) {
                            entered.notify_one();
                            resume_rx
                                .lock()
                                .unwrap()
                                .recv_timeout(Duration::from_secs(3))
                                .unwrap();
                        }
                    }
                })),
                panic_in_release_tail_once: Some(Arc::clone(&tail_panic)),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    crate::driver::rt_contract::testing::arm_executor(&handle).await;
    let first = supervisor.begin_e_stop_checked();
    let pinned = supervisor.finish_e_stop_checked(first).await.unwrap();
    assert_eq!(pinned.0, SafetyState::EStop);

    pause_next.store(true, Ordering::Release);
    tokio::time::timeout(Duration::from_secs(3), entered.notified())
        .await
        .unwrap();
    assert!(supervisor.safety_route().is_none());

    // Register after the final executor wake check and before the release tail unwinds.
    let second = supervisor.begin_e_stop_checked();
    let third = supervisor.begin_e_stop_checked();
    let mut second = std::pin::pin!(supervisor.finish_e_stop_checked_with_source(second));
    let mut third = std::pin::pin!(supervisor.finish_e_stop_checked_with_source(third));
    assert!(futures_util::poll!(&mut second).is_pending());
    assert!(futures_util::poll!(&mut third).is_pending());
    assert_eq!(supervisor.test_requested_estop_count(), 3);
    tail_panic.store(true, Ordering::Release);
    resume_tx.send(()).unwrap();

    let (second, third) = tokio::time::timeout(Duration::from_secs(3), async {
        tokio::join!(second, third)
    })
    .await
    .unwrap();
    let obs = supervisor.observation().await.unwrap();
    let hold = obs.safe_hold.unwrap();
    let fourth = supervisor.begin_e_stop_checked();
    let fifth = supervisor.begin_e_stop_checked();
    let (fourth, fifth) = tokio::join!(
        supervisor.finish_e_stop_checked_with_source(fourth),
        supervisor.finish_e_stop_checked_with_source(fifth),
    );
    let later_hold = supervisor.observation().await.unwrap().safe_hold.unwrap();
    let disable = supervisor
        .emergency_process_exit_disable_until(Instant::now() + Duration::from_secs(2))
        .await;
    handle.stop_and_join();

    assert_eq!(disable, PanicDisableOutcome::Confirmed);
    for ack in [
        second.unwrap(),
        third.unwrap(),
        fourth.unwrap(),
        fifth.unwrap(),
    ] {
        assert!(ack.is_from_safe_hold_sample());
        assert_eq!((ack.state, ack.epoch), (SafetyState::EStop, obs.epoch_id));
    }
    assert_eq!(
        hold.reason,
        crate::rt_core::safe_hold::SafeHoldReason::ControlPanic
    );
    // Outer-unwind protection issues the fourth generation before entering SAFE-HOLD.
    assert_eq!((hold.estop_requested, hold.estop_applied), (4, 4));
    assert_eq!(
        (later_hold.estop_requested, later_hold.estop_applied),
        (6, 6)
    );
    let EstopWait::Resolved(prior) = supervisor.estop_reg.lock().unwrap().register_or_resolve(1)
    else {
        panic!("earlier owner acknowledgement was lost during SAFE-HOLD entry");
    };
    assert_eq!(prior.unwrap(), pinned);
}

#[test]
fn park_rearm_caller_is_rejected_with_torque_off() {
    use crate::supervisor::driver_transitions::EnableOrigin;

    let config = ArmConfig::default();
    let driver = HoldFixture {
        dof: config.dof,
        enabled: false,
        position_inhibit_mask: 1,
    };
    assert!(driver.is_hardware_disarmed_confirmed());
    let mut inner = SupervisorInner::new(config).with_driver(Box::new(driver));
    inner.is_torqued = false;
    inner.torque_intent = crate::supervisor::TorqueIntent::Off;
    assert_eq!(
        inner.check_position_inhibit_recovery_gate(EnableOrigin::ParkRearm {
            action_id: 1,
            stop_gen: inner.current_stop_gen(),
        }),
        Err(crate::supervisor::position_inhibit::CODE_CALLER_NOT_AUTHORIZED)
    );
}
