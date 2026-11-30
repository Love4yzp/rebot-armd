use super::*;
use crate::rt_contract_conformance::{assert_observed, zero_tx_allowance, Rig};
use armd::driver::rt_contract::{ReleaseIo, RtDriverExt, StopOutput, TorqueEvidence, TorqueReg};
use armd::driver::{DisableKind, DisableProtectiveReason};

struct DamiaoRig {
    bus: ForwardingTestBus,
    clock: Arc<MockClock>,
    driver: DamiaoArmDriver<ForwardingTestBus>,
}

impl DamiaoRig {
    fn enabled() -> Self {
        let (bus, clock) = ForwardingTestBus::new();
        let driver = enable_two_joint_driver(&bus, &clock);
        Self { bus, clock, driver }
    }

    fn sample(&mut self, axis: u8, state: u8, timestamp: Instant) {
        self.bus.rx.lock().unwrap().push_back((
            ForwardingTestBus::feedback_frame(axis, state, 0.0),
            Some(timestamp),
        ));
    }
}

impl Rig for DamiaoRig {
    fn adapter(&mut self) -> &mut dyn RtDriverExt {
        self.driver.rt_ext_mut().unwrap()
    }

    fn now(&self) -> Instant {
        self.clock.now()
    }

    fn attempted(&self) -> usize {
        self.bus.tx.lock().unwrap().len()
    }
}

#[test]
fn damiao_ordinary_hold_respects_zero_tx_and_shared_rx_allowance() {
    let mut rig = DamiaoRig::enabled();
    rig.clock.advance(Duration::from_millis(5));
    let hold = [JointTarget::position(0.0), JointTarget::position(0.0)];
    zero_tx_allowance(&mut rig, &hold);

    let cutoff = rig.now() + Duration::from_millis(10);
    let now = rig.now();
    rig.sample(1, 1, now);
    rig.sample(2, 1, now);
    rig.adapter().begin_release(ReleaseIo {
        release_seq: 2,
        tx_cutoff: cutoff,
        rx_remaining: 1,
        tx_remaining: 1,
    });
    let mut states = Vec::new();
    for expected in [1, 0] {
        assert_eq!(
            rig.driver
                .read_joint_states_budgeted(&mut states, cutoff, 64)
                .unwrap(),
            (expected, true)
        );
    }
    let used = rig.adapter().end_release();
    assert_eq!((used.rx, used.tx, used.rx_drained), (1, 0, false));
}

#[test]
fn damiao_evidence_rejects_status_queued_during_disable_and_retry() {
    for retry in [false, true] {
        let (mut bus, clock) = ForwardingTestBus::new();
        bus.disable_tx_delay = Duration::from_micros(100);
        let driver = enable_two_joint_driver(&bus, &clock);
        let mut rig = DamiaoRig { bus, clock, driver };
        let mut samples = [TorqueEvidence::UNKNOWN; 2];
        let now = rig.now();
        rig.sample(1, 1, now);
        rig.driver.read_joint_states().unwrap();
        assert_eq!(rig.adapter().torque_evidence_into(&mut samples[..1]), 1);
        assert_observed(samples[0], TorqueReg::On, 1);

        let cutoff = rig.now();
        rig.adapter().begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: cutoff,
            rx_remaining: 0,
            tx_remaining: 0,
        });
        rig.driver
            .begin_disable_torque_budgeted(
                DisableKind::DisableProtective {
                    reason: DisableProtectiveReason::ProcessExit,
                },
                0,
            )
            .unwrap();
        let used = rig.adapter().end_release();
        assert_eq!(used.tx, 0);

        if retry {
            rig.bus.rx.lock().unwrap().clear();
            rig.clock.advance(Duration::from_millis(20));
            let cutoff = rig.now() + Duration::from_millis(10);
            rig.adapter().begin_release(ReleaseIo {
                release_seq: 2,
                tx_cutoff: cutoff,
                rx_remaining: 0,
                tx_remaining: 0,
            });
            rig.driver.poll_torque_budgeted(cutoff, 0).unwrap();
            rig.adapter().end_release();
        }

        // The scripted bus queues Off statuses inside transmit(), after
        // submission and before applying the command.
        assert_eq!(rig.bus.rx.lock().unwrap().len(), 2);
        assert_eq!(rig.adapter().torque_evidence_into(&mut samples), 2);
        assert!(samples.iter().all(|s| s.state == TorqueReg::Unknown));
        rig.driver.read_joint_states().unwrap();
        rig.adapter().torque_evidence_into(&mut samples);
        assert!(samples.iter().all(|s| s.state == TorqueReg::Unknown));

        rig.sample(1, 0, rig.now());
        rig.driver.read_joint_states().unwrap();
        rig.adapter().torque_evidence_into(&mut samples);
        assert_observed(samples[0], TorqueReg::Off, 1);
        assert!(samples[0].request_seq > samples[0].last_torque_tx_seq);
        assert_eq!(samples[1].state, TorqueReg::Unknown);
    }
}

#[test]
fn damiao_stop_reports_the_axis_of_expired_hold_work() {
    let mut rig = DamiaoRig::enabled();
    rig.clock.advance(Duration::from_millis(5));
    let hold = [JointTarget::position(0.0), JointTarget::position(0.0)];
    let cutoff = rig.now() + Duration::from_millis(10);
    rig.adapter().begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: cutoff,
        rx_remaining: 0,
        tx_remaining: 1,
    });
    let output = rig.adapter().write_stop_hold(&hold).unwrap();
    let StopOutput::Deferred { unsent_mask } = output else {
        panic!("expected one pending axis, got {output:?}");
    };
    assert_eq!(unsent_mask.count_ones(), 1);
    rig.adapter().end_release();
    rig.clock.advance(Duration::from_millis(45));
    let cutoff = rig.now() + Duration::from_millis(10);
    rig.adapter().begin_release(ReleaseIo {
        release_seq: 2,
        tx_cutoff: cutoff,
        rx_remaining: 0,
        tx_remaining: 2,
    });
    assert_eq!(
        rig.adapter().write_stop_hold(&hold).unwrap(),
        StopOutput::Stalled {
            axis: unsent_mask.trailing_zeros() as u8
        }
    );
    rig.adapter().end_release();
}

#[test]
fn damiao_known_limit_accepts_pre_wire_status_after_empty_host_read() {
    for retry in [false, true] {
        let (mut bus, clock) = ForwardingTestBus::new();
        bus.enqueue_disable_only = true;
        let driver = enable_two_joint_driver(&bus, &clock);
        let mut rig = DamiaoRig { bus, clock, driver };
        rig.driver.read_joint_states().unwrap();
        rig.bus.clear_tx();
        rig.driver
            .begin_disable_torque_budgeted(
                DisableKind::DisableProtective {
                    reason: DisableProtectiveReason::ProcessExit,
                },
                0,
            )
            .unwrap();
        if retry {
            rig.driver.read_joint_states().unwrap();
            rig.bus.clear_tx();
            rig.clock.advance(Duration::from_millis(20));
            let cutoff = rig.now() + Duration::from_millis(10);
            rig.driver.poll_torque_budgeted(cutoff, 0).unwrap();
        }
        assert_eq!(
            rig.bus.take_tx().iter().filter(|f| f.data == CMD_DISABLE).count(),
            2
        );
        assert!(rig.bus.rx.lock().unwrap().is_empty());
        rig.driver.read_joint_states().unwrap();
        let mut samples = [TorqueEvidence::UNKNOWN; 2];
        rig.adapter().torque_evidence_into(&mut samples);
        assert!(samples.iter().all(|sample| sample.state == TorqueReg::Unknown));

        // D-EVID known limit: the empty host RX read can precede delivery of
        // the queued disable frames. An independent Off status can qualify.
        rig.clock.advance(Duration::from_micros(100));
        rig.sample(1, 0, rig.now());
        rig.driver.read_joint_states().unwrap();
        rig.adapter().torque_evidence_into(&mut samples);
        assert_observed(samples[0], TorqueReg::Off, 1);
        assert_eq!(samples[1].state, TorqueReg::Unknown);
        assert_eq!(*rig.bus.motor_states.lock().unwrap(), [1, 1]);
    }
}

#[test]
fn damiao_known_limit_is_shared_by_legacy_and_rt_evidence() {
    for retry in [false, true] {
        let (mut bus, clock) = ForwardingTestBus::new();
        bus.enqueue_disable_only = true;
        let driver = enable_two_joint_driver(&bus, &clock);
        let mut rig = DamiaoRig { bus, clock, driver };
        rig.driver.read_joint_states().unwrap();
        rig.bus.clear_tx();
        rig.driver
            .begin_disable_torque_budgeted(
                DisableKind::DisableProtective {
                    reason: DisableProtectiveReason::ProcessExit,
                },
                0,
            )
            .unwrap();
        if retry {
            rig.driver.read_joint_states().unwrap();
            rig.bus.clear_tx();
            rig.clock.advance(Duration::from_millis(20));
            let cutoff = rig.now() + Duration::from_millis(10);
            rig.driver.poll_torque_budgeted(cutoff, 0).unwrap();
        }
        assert_eq!(rig.bus.take_tx().iter().filter(|f| f.data == CMD_DISABLE).count(), 2);
        assert!(rig.bus.rx.lock().unwrap().is_empty());
        rig.driver.read_joint_states().unwrap();
        assert!(!rig.driver.legacy_disarm_sample_accepted(0));

        rig.clock.advance(Duration::from_micros(100));
        rig.sample(1, 0, rig.now());
        rig.driver.read_joint_states().unwrap();
        assert!(rig.driver.legacy_disarm_sample_accepted(0));
        assert!(!rig.driver.legacy_disarm_sample_accepted(1));
        let mut samples = [TorqueEvidence::UNKNOWN; 2];
        rig.adapter().torque_evidence_into(&mut samples);
        assert_observed(samples[0], TorqueReg::Off, 1);
        assert_eq!(samples[1].state, TorqueReg::Unknown);
        assert_eq!(*rig.bus.motor_states.lock().unwrap(), [1, 1]);
    }
}

#[test]
fn damiao_rt_begin_reopens_a_matching_release_pass() {
    use armd::driver::{BoundedTxExt, BusRecoveryExt, ModeSwitchExt};
    use armd::motor_mode::ModeTxResult;

    let mut rig = DamiaoRig::enabled();
    rig.driver.begin_control_release(100);
    for (seq, grant) in [(101, 0), (102, 1)] {
        rig.driver.reset_standalone_tx_pass();
        rig.driver.read_joint_states().unwrap();
        rig.bus.clear_tx();
        let before = rig.driver.release_budget_consumed().1;
        let cutoff = rig.now() + Duration::from_millis(10);
        assert!(matches!(
            rig.driver
                .mode_switch_try_send_status_refresh(0, cutoff, &mut || Ok(())),
            ModeTxResult::Sent { .. }
        ));
        assert_eq!(rig.driver.release_budget_consumed().1, before + 1);
        assert_eq!(rig.attempted(), 1);

        rig.clock.advance(Duration::from_millis(50));
        rig.bus.clear_tx();
        let cutoff = rig.now() + Duration::from_millis(10);
        rig.adapter().begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 0,
            tx_remaining: grant,
        });
        assert_eq!(rig.driver.release_budget_consumed(), (0, 0));
        if grant > 0 {
            assert!(matches!(
                rig.driver
                    .mode_switch_try_send_status_refresh(0, cutoff, &mut || Ok(())),
                ModeTxResult::Sent { .. }
            ));
        }
        let used = rig.adapter().end_release();
        assert_eq!((used.rx, used.tx), (0, grant));
        assert_eq!(rig.attempted(), usize::from(grant));
    }

    for scenario in ["adapter release", "RX drain", "panic disable", "standalone poll and TX"] {
        for grant in [0, 1] {
            let mut rig = DamiaoRig::enabled();
            let cutoff = rig.now() + Duration::from_millis(10);
            let mut io = ReleaseIo {
                release_seq: 103,
                tx_cutoff: cutoff,
                rx_remaining: 1,
                tx_remaining: 1,
            };
            rig.adapter().begin_release(io);
            assert!(matches!(
                rig.driver.mode_switch_try_send_status_refresh(0, cutoff, &mut || Ok(())),
                ModeTxResult::Sent { .. }
            ));
            let used = rig.adapter().end_release();
            assert_eq!((used.rx, used.tx), (0, 1));

            rig.clock.advance(Duration::from_millis(50));
            let cutoff = rig.now() + Duration::from_millis(10);
            match scenario {
                "adapter release" => {}
                "RX drain" => rig.driver.drain_rx_only_bounded(None).unwrap(),
                "panic disable" => {
                    let _ = rig.driver.panic_disable_step(true, cutoff);
                    assert!(rig.bus.take_tx().iter().any(|f| f.data == CMD_DISABLE));
                }
                // Contract coverage only: the pre-r6 adoption flag already reset
                // after this path, so this case does not distinguish r6 from r5.
                "standalone poll and TX" => {
                    rig.driver.read_joint_states().unwrap();
                    let before = rig.driver.release_budget_consumed().1;
                    assert!(matches!(
                        rig.driver.mode_switch_try_send_status_refresh(0, cutoff, &mut || Ok(())),
                        ModeTxResult::Sent { .. }
                    ));
                    assert_eq!(rig.driver.release_budget_consumed().1, before + 1);
                }
                _ => unreachable!(),
            }

            rig.clock.advance(Duration::from_millis(50));
            rig.bus.clear_tx();
            io.tx_cutoff = rig.now() + Duration::from_millis(10);
            io.rx_remaining = 0;
            io.tx_remaining = grant;
            rig.adapter().begin_release(io);
            assert_eq!(rig.driver.release_budget_consumed(), (0, 0), "{scenario}");
            if grant == 1 {
                let result = rig.driver.mode_switch_try_send_status_refresh(0, io.tx_cutoff, &mut || Ok(()));
                assert!(matches!(result, ModeTxResult::Sent { .. }), "{scenario}: {result:?}");
            }
            let result = rig.driver.mode_switch_try_send_status_refresh(1, io.tx_cutoff, &mut || Ok(()));
            assert!(matches!(result, ModeTxResult::Backpressure), "{scenario}: {result:?}");
            let used = rig.adapter().end_release();
            assert_eq!((used.rx, used.tx), (0, grant), "{scenario}");
            assert_eq!(rig.attempted(), usize::from(grant), "{scenario}");
        }
    }
}

#[test]
fn damiao_startup_survey_reports_every_axis_and_mints_separate_evidence() {
    use armd::driver::rt_contract::{AxisProbe, ProbeReport};
    for (states, expected) in [
        ([1, 0], [(TorqueReg::On, None), (TorqueReg::Off, None)]),
        ([0xD, 2], [(TorqueReg::Unknown, Some(0xD)), (TorqueReg::Unknown, None)]),
    ] {
        let (bus, clock) = ForwardingTestBus::new();
        bus.set_states(states[0], states[1]);
        let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
        let adapter = driver.rt_ext_mut().unwrap();
        let mut evidence = [TorqueEvidence::UNKNOWN; 2];
        adapter.torque_evidence_into(&mut evidence);
        assert!(evidence.iter().all(|sample| sample.state == TorqueReg::Unknown));

        let mut axes = [AxisProbe::Unknown; 2];
        let report = adapter.startup_probe(Instant::now() + Duration::from_millis(50), &mut axes);
        assert_eq!(report, ProbeReport { queried: true, tx: 2, rx: 2, complete: true, failure: None });
        for (axis, (torque, fault)) in expected.into_iter().enumerate() {
            assert_eq!(axes[axis], AxisProbe::Answered {
                torque, fault, mode: None, position_fresh: true, at: clock.now(),
            });
        }
        adapter.torque_evidence_into(&mut evidence);
        for (sample, (torque, _)) in evidence.into_iter().zip(expected) {
            assert_eq!(sample.state, torque);
            assert_eq!(sample.last_torque_tx_seq, 0);
        }
        assert_eq!(bus.take_tx(), vec![damiao::build_refresh_frame(1), damiao::build_refresh_frame(2)]);
    }
}

#[test]
fn damiao_hold_reply_requires_its_own_marker_and_rejects_adverse_state() {
    use armd::driver::BoundedTxExt;

    let mut rig = DamiaoRig::enabled();
    rig.driver.read_joint_states().unwrap();
    rig.adapter().begin_startup_hold_tracking();
    let mut torque = [TorqueEvidence::UNKNOWN; 2];
    rig.adapter().torque_evidence_into(&mut torque);
    let torque_tx = torque.map(|ev| ev.last_torque_tx_seq);
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0);

    let targets = std::array::from_fn::<_, 2, _>(|_| JointTarget::position(0.0));
    let tx_at = rig.now();
    let report = rig.driver.write_measured_hold_masked(0b11, &targets).unwrap();
    assert_eq!((report.sent_any, report.outcome), (true, TxBatchOutcome::Complete));
    rig.driver.read_joint_states().unwrap();
    // The fake's immediate replies carry the same timestamp as TX.
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0);

    rig.clock.advance(Duration::from_millis(1));
    rig.sample(1, 1, rig.now());
    rig.sample(2, 0, rig.now());
    rig.sample(2, 1, rig.now());
    rig.driver.read_joint_states().unwrap();
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0b01);
    rig.adapter().torque_evidence_into(&mut torque);
    assert_eq!(torque.map(|ev| ev.last_torque_tx_seq), torque_tx);

    rig.bus.rx.lock().unwrap().push_back((ForwardingTestBus::feedback_frame(1, 0, 0.0), None));
    rig.driver.read_joint_states().unwrap();
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0b01);

    rig.clock.advance(Duration::from_millis(1));
    rig.driver.reset_standalone_tx_pass();
    assert!(rig.driver.write_measured_hold_masked(0b01, &targets).unwrap().sent_any);
    rig.sample(1, 1, tx_at);
    rig.driver.read_joint_states().unwrap();
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0);

    rig.clock.advance(Duration::from_millis(80));
    rig.bus.clear_tx();
    let mut states = Vec::with_capacity(2);
    let cutoff = rig.now() + Duration::from_millis(5);
    assert_eq!(rig.driver.read_joint_states_safe_hold(&mut states, cutoff, 2).unwrap(), (0, false));
    assert!(rig.bus.take_tx().is_empty());
}

#[test]
fn damiao_hold_rejects_realtime_clock_step_after_tx() {
    const OFFSET_NS: i128 = 1_700_000_000_000_000_000;
    for (clock_step_ns, accepted_mask) in [(0, 0b01), (500, 0b01), (100_000, 0), (2_000_000, 0)] {
        let mut rig = DamiaoRig::enabled();
        rig.driver.read_joint_states().unwrap();
        rig.adapter().begin_startup_hold_tracking();
        *rig.bus.kernel_rx_offset_ns.lock().unwrap() = Some(OFFSET_NS);
        let targets = std::array::from_fn::<_, 2, _>(|_| JointTarget::position(0.0));
        assert!(rig.driver.write_measured_hold_masked(0b01, &targets).unwrap().sent_any);
        rig.clock.advance(Duration::from_millis(1));
        *rig.bus.kernel_rx_offset_ns.lock().unwrap() = Some(OFFSET_NS + clock_step_ns);
        rig.sample(1, 1, rig.now());
        rig.driver.read_joint_states().unwrap();
        assert_eq!(rig.adapter().startup_hold_on_mask(), accepted_mask);

        // A correctly witnessed reply to the same TX still qualifies.
        *rig.bus.kernel_rx_offset_ns.lock().unwrap() = Some(OFFSET_NS);
        rig.clock.advance(Duration::from_millis(1));
        rig.sample(1, 1, rig.now());
        rig.driver.read_joint_states().unwrap();
        assert_eq!(rig.adapter().startup_hold_on_mask(), 0b01);
    }
}

#[test]
fn damiao_hold_ignores_clock_shifted_pre_tx_status_and_accepts_a_later_reply() {
    const TX_OFFSET_NS: i128 = 1_700_000_000_000_000_000;
    let mut rig = DamiaoRig::enabled();
    rig.driver.read_joint_states().unwrap();
    rig.adapter().begin_startup_hold_tracking();
    *rig.bus.kernel_rx_offset_ns.lock().unwrap() = Some(TX_OFFSET_NS);
    let targets = [JointTarget::position(0.0), JointTarget::position(0.0)];
    let sent_at = rig.now();
    assert!(rig.driver.write_measured_hold_masked(0b01, &targets).unwrap().sent_any);
    rig.clock.advance(Duration::from_millis(1));

    // The fake converts enqueued Instants using the dequeue offset. A 500 ns
    // decrease there makes the original pre-TX kernel stamp map to TX + 400 ns.
    *rig.bus.kernel_rx_offset_ns.lock().unwrap() = Some(TX_OFFSET_NS - 500);
    let pre_tx = sent_at - Duration::from_nanos(100);
    let remapped = pre_tx + Duration::from_nanos(500);
    rig.sample(1, 1, remapped);
    rig.driver.read_joint_states().unwrap();
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0);

    rig.sample(1, 1, sent_at + Duration::from_micros(270));
    rig.sample(1, 0, remapped);
    rig.driver.read_joint_states().unwrap();
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0b01);
}

#[test]
fn damiao_startup_survey_rejects_prefence_and_post_deadline_frames() {
    use armd::driver::rt_contract::AxisProbe;
    for mask in [0, 0b01] {
        let (mut bus, clock) = ForwardingTestBus::new();
        bus.status_reply_mask = mask;
        bus.rx.lock().unwrap().push_back((
            ForwardingTestBus::feedback_frame(2, 1, 0.0),
            Some(clock.now()),
        ));
        let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
        let mut axes = [AxisProbe::Unknown; 2];
        let report = driver.rt_ext_mut().unwrap().startup_probe(
            Instant::now() + Duration::from_millis(10), &mut axes,
        );
        assert!(report.complete && report.queried);
        assert_eq!((report.tx, report.rx), (2, 1 + u16::from(mask != 0)));
        assert_eq!(axes[1], AxisProbe::Silent);
        assert_eq!(axes[0] == AxisProbe::Silent, mask == 0);
        assert_eq!(bus.take_tx(), vec![damiao::build_refresh_frame(1), damiao::build_refresh_frame(2)]);
    }

    let (mut bus, _) = ForwardingTestBus::new();
    bus.status_reply_mask = 0b10;
    bus.status_rx_delay = Duration::from_millis(25);
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
    let mut axes = [AxisProbe::Unknown; 2];
    let report = driver.rt_ext_mut().unwrap().startup_probe(
        Instant::now() + Duration::from_millis(10), &mut axes,
    );
    assert_eq!(report.tx, 2);
    assert_eq!(report.rx, 1);
    assert!(!report.complete);
    assert_eq!(report.failure, Some(armd::driver::rt_contract::ProbeFailure::Deadline));
    assert_eq!(axes, [AxisProbe::Silent; 2]);
    assert_eq!(bus.take_tx(), vec![damiao::build_refresh_frame(1), damiao::build_refresh_frame(2)]);
}

#[test]
fn damiao_startup_survey_hold_witness_requires_fifty_microseconds() {
    use armd::driver::rt_contract::AxisProbe;

    for (delay_ns, expected_mask) in [(49_999, 0), (50_000, 0b01)] {
        let (mut bus, _) = ForwardingTestBus::new();
        bus.set_states(1, 0);
        bus.status_rx_delay = Duration::from_nanos(delay_ns);
        let mut driver = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2]);
        let adapter = driver.rt_ext_mut().unwrap();
        let mut axes = [AxisProbe::Unknown; 2];
        assert!(adapter.startup_probe(Instant::now() + Duration::from_millis(50), &mut axes).complete);
        assert!(matches!(axes[0], AxisProbe::Answered { torque: TorqueReg::On, .. }));
        assert_eq!(adapter.startup_survey_hold_mask(), expected_mask);
    }
}

#[test]
fn damiao_survey_keeps_unsafe_classification_but_revokes_adverse_hold_witness() {
    use armd::driver::rt_contract::AxisProbe;

    for adverse in [0, 2, 0xD] {
        let (mut bus, _) = ForwardingTestBus::new();
        bus.set_states(1, 1);
        bus.status_rx_delay = Duration::from_micros(270);
        bus.following_status = [Some(adverse), Some(1)];
        let mut driver = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2]);
        let adapter = driver.rt_ext_mut().unwrap();
        let mut axes = [AxisProbe::Unknown; 2];
        assert!(adapter.startup_probe(Instant::now() + Duration::from_millis(50), &mut axes).complete);
        assert!(axes.iter().all(|axis| matches!(axis, AxisProbe::Answered { torque: TorqueReg::On, .. })));
        assert_eq!(adapter.startup_survey_hold_mask(), 0);
    }
}

#[test]
fn damiao_startup_hold_poll_flushes_buffered_telemetry_without_authorizing_holds() {
    for fail in [false, true] {
        let mut rig = DamiaoRig::enabled();
        rig.driver.read_joint_states().unwrap();
        rig.bus.clear_tx();
        rig.adapter().begin_startup_hold_tracking();
        let bus = rig.driver.can_mut();
        bus.buffer_status = true;
        bus.fail_flush = fail;
        bus.status_rx_delay = Duration::from_micros(270);
        let cutoff = rig.now() + Duration::from_millis(10);
        assert_eq!(rig.adapter().poll_startup_hold(1, 1, cutoff), 0);
        if fail {
            assert!(rig.bus.take_tx().is_empty());
            assert_eq!(rig.driver.can_mut().buffered_status_tx.len(), 1);
            // A later flush may produce feedback but cannot revive eligibility.
            rig.driver.can_mut().fail_flush = false;
            rig.driver.can_mut().flush().unwrap();
        }
        assert_eq!(rig.bus.take_tx(), vec![damiao::build_refresh_frame(1)]);
        rig.driver.read_joint_states_budgeted(&mut Vec::new(), cutoff, 64).unwrap();
        assert_eq!(rig.adapter().startup_hold_on_mask(), 0);
        let hold = [JointTarget::position(0.0), JointTarget::position(0.0)];
        assert!(!rig.driver.write_measured_hold_masked(1, &hold).unwrap().sent_any);
        assert!(rig.bus.take_tx().is_empty());
    }
}

#[test]
fn damiao_startup_hold_cannot_send_over_an_outstanding_status_poll() {
    let mut rig = DamiaoRig::enabled();
    rig.driver.can_mut().status_reply_mask = 0;
    rig.driver.read_joint_states().unwrap();
    rig.adapter().begin_startup_hold_tracking();
    let cutoff = rig.now() + Duration::from_millis(10);
    assert_eq!(rig.adapter().poll_startup_hold(0b01, 0b01, cutoff), 0b01);
    assert_eq!(rig.bus.take_tx().last(), Some(&damiao::build_refresh_frame(1)));
    let hold = [JointTarget::position(0.0), JointTarget::position(0.0)];
    assert!(!rig.driver.write_measured_hold_masked(0b01, &hold).unwrap().sent_any);
    assert!(rig.bus.take_tx().is_empty());

    rig.clock.advance(Duration::from_micros(270));
    rig.sample(1, 1, rig.now());
    rig.driver.read_joint_states_budgeted(&mut Vec::new(), cutoff, 64).unwrap();
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0b01);
    // A cutoff-refused poll never reached CAN and cannot replace the On witness.
    let expired = rig.now();
    assert_eq!(rig.adapter().poll_startup_hold(0b01, 0b01, expired), 0);
    assert_eq!(rig.adapter().startup_hold_on_mask(), 0b01);
    assert!(rig.driver.write_measured_hold_masked(0b01, &hold).unwrap().sent_any);
}

#[test]
fn damiao_startup_status_tx_error_is_silent_only_without_axis_rx() {
    use armd::driver::rt_contract::{AxisProbe, ProbeFailure};

    for with_rx in [false, true] {
        let (mut bus, clock) = ForwardingTestBus::new();
        bus.fail_status_tx = true;
        if with_rx {
            bus.rx.lock().unwrap().push_back((
                ForwardingTestBus::feedback_frame(2, 1, 0.0),
                Some(clock.now()),
            ));
        }
        let mut driver = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2]);
        let mut axes = [AxisProbe::Unknown; 2];
        let report = driver.rt_ext_mut().unwrap().startup_probe(
            Instant::now() + Duration::from_millis(10), &mut axes,
        );

        assert!(report.queried);
        assert_eq!((report.tx, report.rx), (2, u16::from(with_rx)));
        assert_eq!(report.complete, !with_rx);
        assert_eq!(report.failure, with_rx.then_some(ProbeFailure::Transport));
        assert_eq!(axes, [if with_rx { AxisProbe::Unknown } else { AxisProbe::Silent }; 2]);
    }
}

#[test]
fn damiao_startup_survey_preserves_prefence_feedback_freshness() {
    use armd::driver::rt_contract::AxisProbe;

    let (mut bus, clock) = ForwardingTestBus::new();
    bus.status_reply_mask = 0;
    let at = clock.now();
    bus.rx.lock().unwrap().push_back((
        ForwardingTestBus::feedback_frame(2, 0, 0.0),
        Some(at),
    ));
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus, vec![1, 2]);
    let mut axes = [AxisProbe::Unknown; 2];
    let report = driver.rt_ext_mut().unwrap().startup_probe(
        Instant::now() + Duration::from_millis(10), &mut axes,
    );

    assert!(report.complete);
    assert_eq!(axes, [AxisProbe::Silent; 2]);
    assert_eq!(driver.feedback_instants(), [None, Some(at)]);
}

#[test]
fn damiao_startup_survey_mode_comes_from_readback_and_expires_after_silence() {
    use armd::driver::rt_contract::{AxisProbe, VerifiedMode};

    let (bus, clock) = ForwardingTestBus::new();
    let mut driver = DamiaoArmDriver::new_without_timeout_check(bus.clone(), vec![1, 2]);
    let mut axes = [AxisProbe::Unknown; 2];
    let deadline = || Instant::now() + Duration::from_millis(10);
    let readback_started = clock.now();
    driver.check_mapping_ranges();
    let readback_completed = clock.now();
    assert!(readback_completed > readback_started);
    bus.set_states(1, 1);
    let report = driver.rt_ext_mut().unwrap().startup_probe(deadline(), &mut axes);
    assert!(report.complete);
    for axis in axes {
        assert!(matches!(axis, AxisProbe::Answered {
            torque: TorqueReg::On,
            mode: Some(VerifiedMode { value, verified_at: at }),
            at: feedback_at,
            ..
        } if value == CTRL_MODE_POS_VEL as u8
            && at >= readback_started && at < readback_completed && at < feedback_at));
    }

    driver.can_mut().status_reply_mask = 0b01;
    let report = driver.rt_ext_mut().unwrap().startup_probe(deadline(), &mut axes);
    assert!(report.complete);
    assert_eq!(axes[1], AxisProbe::Silent);
    clock.advance(Duration::from_secs(1));

    driver.can_mut().status_reply_mask = 0b11;
    let report = driver.rt_ext_mut().unwrap().startup_probe(deadline(), &mut axes);
    assert!(report.complete);
    assert!(matches!(axes[0], AxisProbe::Answered { torque: TorqueReg::On, mode: Some(_), .. }));
    assert!(matches!(axes[1], AxisProbe::Answered { torque: TorqueReg::On, mode: None, .. }));
}
