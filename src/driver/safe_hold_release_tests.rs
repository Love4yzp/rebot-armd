use super::*;
use crate::rt_core::urgent::EstopState;

fn resting_driver() -> (DamiaoArmDriver<TestBus>, TestBus, Arc<MockClock>) {
    damiao_driver_with_rest_samples(3)
}

fn damiao_driver_with_rest_samples(
    samples: usize,
) -> (DamiaoArmDriver<TestBus>, TestBus, Arc<MockClock>) {
    let (mut bus, clock) = TestBus::new();
    bus.immediate_tx = true;
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), (1..=7).collect());
    let mut arm_joints = [0; crate::rt_core::mailbox::MAX_DOF];
    arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; crate::rt_core::mailbox::MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    driver.read_joint_states().unwrap();
    for _ in 0..samples {
        clock.advance(Duration::from_millis(10));
        for axis in 1..=7 {
            bus.push_feedback(axis, 0.0, 1, &DamiaoLimits::default());
        }
        driver.read_joint_states().unwrap();
    }
    bus.clear_tx();
    (driver, bus, clock)
}

#[test]
fn safe_hold_release_damiao_waits_for_the_causal_rest_window() {
    let (mut driver, bus, clock) = damiao_driver_with_rest_samples(1);
    assert!(driver.is_feedback_valid());
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::PendingDrainOrWindow
    );

    let estop = EstopState::new();
    estop.latch_safe_hold_entry();
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    let now = clock.now();
    assert!(matches!(
        driver.begin_safe_hold_release(&permit, now, now + Duration::from_millis(20)),
        Ok(TorqueProgress::Pending { .. })
    ));
    assert!(bus.tx_frames().is_empty());
    assert!(!estop.release_dispatching());
}

#[test]
fn safe_hold_release_robstride_respects_ordinary_grant_and_submits_once_per_axis() {
    use crate::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use crate::protocol::robstride;
    use crate::rt_core::mailbox::MAX_DOF;

    let period = Duration::from_millis(20);
    let (mut bus, clock) = TestBus::new();
    bus.immediate_tx = true;
    let mut driver = RobStrideArmDriver::new(bus.clone(), vec![1, 2]);
    let mut arm_joints = [0; MAX_DOF];
    arm_joints[1] = 1;
    driver.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 2,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    let begin = |driver: &mut RobStrideArmDriver<TestBus>, release_seq, tx_remaining| {
        driver.begin_release(ReleaseIo {
            release_seq,
            tx_cutoff: clock.now() + period,
            rx_remaining: 4,
            tx_remaining,
        });
    };
    let mut states = Vec::with_capacity(2);
    begin(&mut driver, 1, 0);
    driver
        .read_joint_states_budgeted(&mut states, clock.now() + period, 4)
        .unwrap();
    driver.end_release();
    for seq in 2..=4 {
        clock.advance(period);
        for id in [1, 2] {
            let reply = CanFrame::new_extended(
                robstride::build_feedback_extended_id(0, id, 0xFD),
                &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
            )
            .unwrap();
            bus.rx.lock().unwrap().push_back((reply, Some(clock.now())));
        }
        begin(&mut driver, seq, 0);
        driver
            .read_joint_states_budgeted(&mut states, clock.now() + period, 4)
            .unwrap();
        driver.end_release();
    }
    assert_eq!(
        driver.rest_pose_gate_status(),
        RestPoseGateStatus::Confirmed
    );
    assert!(driver.doc_based_unqualified());

    let estop = EstopState::new();
    estop.latch_safe_hold_entry();
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    let now = clock.now();
    let deadline = now + period;
    begin(&mut driver, 5, 0);
    driver
        .begin_safe_hold_release(&permit, now, deadline)
        .unwrap();
    assert_eq!(driver.end_release().tx, 0);
    assert!(bus.tx_frames().is_empty());
    assert!(!estop.release_dispatching());

    bus.set_on_tx(|_| Err(TransportError::WouldBlock));
    begin(&mut driver, 6, 1);
    driver
        .begin_safe_hold_release(&permit, now, deadline)
        .unwrap();
    assert_eq!(driver.end_release().tx, 1);
    assert!(bus.tx_frames().is_empty());
    assert!(!estop.release_dispatching());

    bus.set_on_tx(|_| Ok(()));
    begin(&mut driver, 7, 1);
    driver
        .begin_safe_hold_release(&permit, now, deadline)
        .unwrap();
    assert_eq!(driver.end_release().tx, 1);
    let first = robstride::build_stop_frame(1, 0xFD);
    assert_eq!(bus.tx_frames(), [first]);
    assert_eq!(driver.safe_hold_release_affected_mask(), 0b01);

    estop.request_operator_estop();
    begin(&mut driver, 8, 1);
    assert!(matches!(
        driver.poll_safe_hold_release(&permit, now, deadline),
        Ok(TorqueProgress::Done(TorqueOutcome::Unconfirmed))
    ));
    assert_eq!(driver.end_release().tx, 1);
    assert_eq!(
        bus.tx_frames(),
        [first, robstride::build_stop_frame(2, 0xFD)]
    );
    assert_eq!(driver.safe_hold_release_affected_mask(), 0b11);
}

fn disabled_axes(bus: &TestBus) -> Vec<u32> {
    bus.tx_frames()
        .iter()
        .filter(|frame| **frame == damiao::build_disable_frame(frame.id as u16))
        .map(|frame| frame.id)
        .collect()
}

fn release_grant() -> (crate::auth::OperatorAuth, crate::auth::OperatorGrant) {
    let auth = crate::auth::OperatorAuth::enforced("123456", 60);
    let (token, _) = auth.unlock("123456").unwrap();
    let grant = auth.operator_grant(Some(&token));
    (auth, grant)
}

#[test]
fn safe_hold_release_damiao_requires_post_submission_off_from_every_axis() {
    let (mut driver, bus, clock) = resting_driver();
    let estop = Arc::new(EstopState::new());
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    estop.latch_safe_hold_entry();
    let during_submission = Arc::clone(&estop);
    bus.set_on_tx(move |_| {
        assert!(during_submission.release_dispatching());
        during_submission.request_operator_estop();
        Ok(())
    });

    let start = clock.now();
    let deadline = start + Duration::from_millis(30);
    assert!(matches!(
        driver
            .begin_safe_hold_release(&permit, start, deadline)
            .unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert_eq!(disabled_axes(&bus), [1, 2, 3, 4, 5, 6, 7]);
    assert!(estop.release_vetoed());

    let mut states = Vec::with_capacity(7);
    // Even timestamped Off arriving after enqueue cannot be credited before the barrier.
    clock.advance(Duration::from_millis(1));
    for axis in 1..=7 {
        bus.push_feedback(axis, 0.0, 0, &DamiaoLimits::default());
    }
    driver
        .read_joint_states_safe_hold(&mut states, deadline, 32)
        .unwrap();
    assert!(matches!(
        driver
            .poll_safe_hold_release(&permit, start, deadline)
            .unwrap(),
        TorqueProgress::Pending { .. }
    ));
    for axis in 1..=7 {
        assert!(bus.tx_frames().contains(&damiao::build_read_register_frame(
            axis,
            damiao::RID_CTRL_MODE
        )));
    }
    clock.advance(Duration::from_millis(1));
    for id in 1..=7 {
        let request = damiao::build_read_register_frame(id, damiao::RID_CTRL_MODE);
        let reply = CanFrame::new_standard(0x10 + id, &request.data).unwrap();
        bus.rx.lock().unwrap().push_back((reply, Some(clock.now())));
    }
    driver
        .read_joint_states_safe_hold(&mut states, deadline, 32)
        .unwrap();
    assert!(matches!(
        driver
            .poll_safe_hold_release(&permit, start, deadline)
            .unwrap(),
        TorqueProgress::Pending { .. }
    ));
    for round in 1..=2 {
        clock.advance(Duration::from_millis(1));
        for axis in 1..=7 {
            assert_eq!(
                bus.tx_frames()
                    .iter()
                    .filter(|frame| **frame == damiao::build_refresh_frame(axis))
                    .count(),
                round,
            );
            bus.push_feedback(axis, 0.0, 0, &DamiaoLimits::default());
        }
        driver
            .read_joint_states_safe_hold(&mut states, deadline, 32)
            .unwrap();
        clock.advance(Duration::from_millis(1));
        let progress = driver
            .poll_safe_hold_release(&permit, start, deadline)
            .unwrap();
        if round == 1 {
            assert!(matches!(progress, TorqueProgress::Pending { .. }));
        } else {
            assert!(matches!(
                progress,
                TorqueProgress::Done(TorqueOutcome::Confirmed)
            ));
        }
    }
    assert_eq!(disabled_axes(&bus), [1, 2, 3, 4, 5, 6, 7]);
    assert!(estop.is_latched());
}

#[test]
fn safe_hold_release_damiao_estop_just_before_cas_sends_no_disable() {
    let (driver, bus, clock) = resting_driver();
    let estop = Arc::new(EstopState::new());
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    estop.latch_safe_hold_entry();
    let inside_send = Arc::clone(&estop);
    let mut driver = driver.with_before_final_tx_gate_hook(Arc::new(move |_| {
        inside_send.request_operator_estop();
    }));
    let start = clock.now();

    assert!(matches!(
        driver.begin_safe_hold_release(&permit, start, start + Duration::from_millis(3)),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert!(disabled_axes(&bus).is_empty());
    assert!(!estop.release_dispatching());
}

#[test]
fn safe_hold_release_damiao_zero_enqueue_reopens_estop_veto() {
    let (mut driver, bus, clock) = resting_driver();
    let estop = Arc::new(EstopState::new());
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    estop.latch_safe_hold_entry();
    let at_attempt = Arc::clone(&estop);
    bus.set_on_tx(move |_| {
        assert!(at_attempt.release_dispatching());
        at_attempt.request_operator_estop();
        Err(TransportError::WouldBlock)
    });
    let start = clock.now();
    let deadline = start + Duration::from_millis(3);

    assert!(matches!(
        driver
            .begin_safe_hold_release(&permit, start, deadline)
            .unwrap(),
        TorqueProgress::Pending { .. }
    ));
    assert!(!estop.release_dispatching());
    assert!(matches!(
        driver.begin_safe_hold_release(&permit, start, deadline),
        Err(ArmDriverError::EstopInhibited)
    ));
    assert!(disabled_axes(&bus).is_empty());
}

#[test]
fn safe_hold_release_damiao_tracks_submitted_and_ambiguous_axes_only() {
    let (mut driver, bus, clock) = resting_driver();
    let estop = EstopState::new();
    estop.latch_safe_hold_entry();
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    bus.set_on_tx(|frame| {
        if *frame == damiao::build_disable_frame(2) {
            Err(TransportError::Io(std::io::Error::from_raw_os_error(
                libc::EIO,
            )))
        } else {
            Ok(())
        }
    });
    let start = clock.now();
    let deadline = start + Duration::from_millis(30);
    assert!(matches!(
        driver.begin_safe_hold_release(&permit, start, deadline),
        Err(ArmDriverError::Transport(TransportError::Io(_)))
    ));
    assert!(estop.release_dispatching());
    assert_eq!(disabled_axes(&bus), [1]);
    // J1 was submitted, J2 may have been delivered. J3–J7 remain eligible for measured hold.
    assert_eq!(driver.safe_hold_release_affected_mask(), 0b11);
    assert!(
        driver
            .poll_safe_hold_release(&permit, start, deadline)
            .is_err()
    );
    assert_eq!(disabled_axes(&bus), [1]);
}

#[test]
fn safe_hold_release_damiao_untimestamped_off_invalidates_active_probe() {
    let (mut driver, bus, clock) = resting_driver();
    let estop = EstopState::new();
    estop.latch_safe_hold_entry();
    let (_auth, grant) = release_grant();
    let permit = crate::rt_core::urgent::SafeHoldReleasePermit::new(&estop, grant);
    let start = clock.now();
    let deadline = start + Duration::from_millis(30);
    let mut states = Vec::with_capacity(7);
    driver
        .begin_safe_hold_release(&permit, start, deadline)
        .unwrap();

    clock.advance(Duration::from_millis(1));
    driver
        .read_joint_states_safe_hold(&mut states, deadline, 32)
        .unwrap();
    driver
        .poll_safe_hold_release(&permit, start, deadline)
        .unwrap();
    clock.advance(Duration::from_millis(1));
    for id in 1..=7 {
        let request = damiao::build_read_register_frame(id, damiao::RID_CTRL_MODE);
        let reply = CanFrame::new_standard(0x10 + id, &request.data).unwrap();
        bus.rx.lock().unwrap().push_back((reply, Some(clock.now())));
    }
    driver
        .read_joint_states_safe_hold(&mut states, deadline, 32)
        .unwrap();
    driver
        .poll_safe_hold_release(&permit, start, deadline)
        .unwrap();
    assert!(bus.tx_frames().contains(&damiao::build_refresh_frame(7)));

    clock.advance(Duration::from_millis(1));
    bus.push_feedback(7, 0.0, 0, &DamiaoLimits::default());
    bus.rx.lock().unwrap().back_mut().unwrap().1 = None;
    clock.advance(Duration::from_millis(1));
    bus.push_feedback(7, 0.0, 0, &DamiaoLimits::default());
    driver
        .read_joint_states_safe_hold(&mut states, deadline, 32)
        .unwrap();

    assert!(matches!(
        driver.poll_safe_hold_release(&permit, start, deadline),
        Err(ArmDriverError::ProtocolStatic(
            "SAFE-HOLD disable reply was ambiguous"
        ))
    ));
    assert_eq!(disabled_axes(&bus), [1, 2, 3, 4, 5, 6, 7]);
}
