// TQ-PR3 redesign + round-1 regression tests:
// - S1: Unproven Feetech disable (`Tx::Unproven`) maps to `Ambiguous`, never `Sent`
// - S4: Partial disable retry all-deferred does not clear `pending_disable`
// - Redesign #1: `rest_gate_observation_never_overstates_coverage`
// - Redesign #2: `enable_expiry_new_reused_terminal`
// - Redesign #3: `stop_settle_deadline_tick_and_idle`
// Included from `tests/safety/torque_shadow.rs`.

/// S1: Partial Feetech disable packet (`Tx::Unproven` from `BoundedIoError::ShortWrite`) MUST NOT
/// be reported as `MotorWriteOutcome::Sent`; it must be tagged `proven=false`, tapped as
/// `MotorWriteOutcome::Ambiguous`, and leave reducer `physically_sent_off_mask == EMPTY`.
#[test]
fn pr3_fix_s1_unproven_feetech_disable_not_reported_as_sent() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{DisableKind, RestPoseEnvelope, StoppedDisableGate};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::transport::{BoundedIoError, DriverClock, Transport, TransportError};
    use std::sync::atomic::{AtomicBool, AtomicU64};

    struct PartialDisableBus {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        fail_torque_disable: bool,
    }
    impl PartialDisableBus {
        fn handle_read_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for PartialDisableBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_read_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_read_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 {
                return Err(TransportError::WouldBlock);
            }
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_bounded_io(&self) -> bool {
            true
        }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), BoundedIoError> {
            let is_torque_write = d.len() >= 7
                && d[0] == 0xFF
                && d[1] == 0xFF
                && (d[4] == ft_wire::INST_WRITE || d[4] == ft_wire::INST_SYNC_WRITE)
                && d[5] == ft_wire::REG_TORQUE_ENABLE;
            if self.fail_torque_disable && is_torque_write {
                return Err(BoundedIoError::ShortWrite { written: 3 });
            }
            self.handle_read_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(
            &mut self,
            d: &[u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<(), BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(
        PartialDisableBus {
            clock: clock.clone(),
            rx: VecDeque::new(),
            fail_torque_disable: true,
        },
        vec![1, 2, 3, 4, 5, 6],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    let mut arm_joints = [0; MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) {
        *slot = i;
    }
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    env.arm_joints_len = 6;
    env.rest_positions.fill(0.0);
    env.position_tolerances.fill(0.05);
    env.max_velocities.fill(0.5);
    env.max_total_deviation = 0.2;
    drv.set_rest_envelope(env);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );

    let mut states = vec![JointState::default(); 6];
    let mut scratch = Vec::with_capacity(6);
    for seq in 1..=4u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        rt.enqueue_at(
            now,
            ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 16,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 6);
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
    }

    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    let cutoff = started_at + Duration::from_millis(12);
    rt.enqueue_at(
        started_at,
        ShadowInputKind::Release {
            release_seq: 5,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        },
    );
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 16,
    });
    drv.tx_ext_mut().unwrap().set_disable_authority(None, None);
    drv.tx_ext_mut().unwrap().set_requested_disable_context(Some(
        armd::driver::ext::RequestedDisableContext {
            key: armd::driver::ext::RequestedDisableOpKey {
                owner_generation: 1,
                op_seq: 1,
            },
            attempt_id: 1,
            logical_started_at: started_at,
            attempt_started_at: started_at,
            owner_epoch: 0,
            lease_gen: None,
            stop_gen: Some(0),
            park: None,
        },
    ));
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64);
    assert!(res.is_ok(), "begin_disable_torque_budgeted failed: {res:?}");
    rt.enqueue_at(
        started_at,
        ShadowInputKind::DisableRequest {
            live_op_id: 10,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        6,
        started_at,
    );
    let _ = drv.service_post_output();

    let mut dispatches = [None; 8];
    let (n, _seq, _dropped) = drv
        .shadow_ext()
        .unwrap()
        .copy_disable_dispatches_since(0, &mut dispatches);
    assert!(
        n >= 1,
        "partial-packet Unproven disable must be recorded in shadow dispatch history"
    );
    assert!(
        dispatches[..n]
            .iter()
            .all(|d| d.is_some_and(|item| !item.proven)),
        "partial-packet Tx::Unproven disable must have proven=false: {:?}",
        &dispatches[..n]
    );

    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::Off, false, true);
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    let st = rt.state().expect("enabled shadow state");
    assert_eq!(
        st.groups[0].physically_sent_off_mask,
        ChannelMask::EMPTY,
        "Tx::Unproven partial disable must NOT mark any axis as physically Sent: {:?}",
        st.groups[0]
    );
    assert_eq!(st.groups[0].torque_intent, TorqueIntent::Off);
    let snap = hub.snapshot();
    let wr_row = snap
        .comparisons_by_kind
        .get(armd::torque::shadow::ShadowEventKind::WriteDisableRequested);
    assert!(
        wr_row.events == 1
            && wr_row.comparisons == 1
            && wr_row.coverage_gaps == 0
            && wr_row.unexplained == 0
            && wr_row.status == armd::torque::shadow::EventKindCoverageStatus::Agrees,
        "Ambiguous Tx::Unproven disable must keep normal comparison (not RestGateUnobserved): {wr_row:?}"
    );
    assert_eq!(snap.coverage_gaps_by_kind.rest_gate_unobserved, 1);
}

/// S4: Single-repeat 2-axis disable where axis 0 sends (`Sent`) and axis 1 defers twice
/// and NEVER sends -> comparator keeps `pending_disable` and fires `ExtraAction` for `0x2`.
#[test]
fn pr3_fix_s4_partial_disable_second_axis_defers_twice_never_sends_diverges() {
    use armd::torque::MAX_CHANNELS;

    let mut cfg = ArmConfig::default();
    cfg.profile_id = Some("ft_2dof_s4".into());
    cfg.dof = 2;
    cfg.joint_names = vec!["j1".into(), "j2".into()];
    cfg.torque_shadow_enabled = true;
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0; 2]),
        ..armd::model::RestingPosePolicy::rebot_dm()
    });
    cfg.rest_pose_tolerance_rad = 0.05;

    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );

    let mut sample_id = 0u64;
    for seq in 1..=3u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        rt.enqueue_at(
            now,
            ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        for ch in 0..2u8 {
            sample_id += 1;
            rt.enqueue_at(
                now,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: ch,
                    sample_id,
                    stamp: RxStampKind::Valid {
                        rx_at: now,
                        drift_ns: 0,
                        live_post_settle: true,
                    },
                    decode_now: now,
                    position_rad: 0.0,
                    velocity_rad_s: Some(0.0),
                    temperature_c: Some(30.0),
                    reported_enabled: Some(true),
                    correlated_after_write_done: Some(now),
                    poll_issued: Some(now),
                    provenance: EvidenceProvenance::HardwareCausal,
                }),
            );
        }
    }

    clock.advance(Duration::from_millis(20));
    let req_at = clock.now();
    rt.enqueue_at(
        req_at,
        ShadowInputKind::DisableRequest {
            live_op_id: 1,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );

    let mut outcomes_partial = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    outcomes_partial[0] = MotorWriteOutcome::Sent;
    outcomes_partial[1] = MotorWriteOutcome::Deferred;
    rt.enqueue_at(
        req_at,
        ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
            device: 0,
            kind: WriteKind::DisableRequested,
            write_done: req_at,
            now: req_at,
            target_mask: ChannelMask::from_count(2),
            outcomes: outcomes_partial,
            ambiguous_gap: false,
        }),
    );

    let mut outcomes_axis1_deferred = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
    outcomes_axis1_deferred[1] = MotorWriteOutcome::Deferred;
    for retry_i in 0..2u64 {
        clock.advance(Duration::from_millis(20));
        let t = clock.now();
        rt.enqueue_at(
            t,
            ShadowInputKind::Release {
                release_seq: 4 + retry_i,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.enqueue_at(
            t,
            ShadowInputKind::DriverObs(ShadowDriverObs::WriteResult {
                device: 0,
                kind: WriteKind::DisableRequested,
                write_done: t,
                now: t,
                target_mask: ChannelMask::bit(1),
                outcomes: outcomes_axis1_deferred,
                ambiguous_gap: false,
            }),
        );
    }

    clock.advance(Duration::from_millis(1100));
    let expired_at = clock.now();
    rt.enqueue_at(
        expired_at,
        ShadowInputKind::Release {
            release_seq: 6,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: true,
        },
    );
    rt.flush_and_drain_sync();

    let snap = hub.snapshot();
    assert!(
        snap.unexplained_divergences_total >= 1,
        "axis 1 deferring twice and never sending must fire an unfulfilled-dispatch divergence: {snap:?}"
    );
    assert!(
        snap.recent_divergences.iter().any(|d| {
            d.category == DivergenceCategory::ExtraAction
                && d.detail.contains("unfulfilled for recipients 0x2")
        }),
        "expected ExtraAction unfulfilled-dispatch divergence for recipient 0x2, got: {:?}",
        snap.recent_divergences
    );
}

/// Redesign Item 1: Rest-gate observation keeps confirmed / refused / pending-stale / unobserved
/// distinct; quarantine, incomplete drain, stale feedback, and recovery never overstate coverage;
/// pending/unobserved never reset rest windows or refuse `TorqueOffWouldDrop`; Feetech internal
/// dispatch gate reports a coverage gap (`rest_gate_unobserved`), never a getter.
#[test]
fn rest_gate_observation_never_overstates_coverage() {
    use armd::driver::RestPoseGateStatus;
    use armd::torque::pr3_model::RestEnvelopeVerdict;

    // 1. All 4 mapped states stay distinct.
    assert_eq!(
        RestEnvelopeVerdict::from_rest_pose_gate(Some(RestPoseGateStatus::Confirmed)),
        RestEnvelopeVerdict::AtRest
    );
    assert_eq!(
        RestEnvelopeVerdict::from_rest_pose_gate(Some(RestPoseGateStatus::RefusedNonRest)),
        RestEnvelopeVerdict::NotAtRest
    );
    assert_eq!(
        RestEnvelopeVerdict::from_rest_pose_gate(Some(RestPoseGateStatus::PendingDrainOrWindow)),
        RestEnvelopeVerdict::PendingOrStale
    );
    assert_eq!(
        RestEnvelopeVerdict::from_rest_pose_gate(Some(RestPoseGateStatus::StaleOrMissing)),
        RestEnvelopeVerdict::PendingOrStale
    );
    assert_eq!(
        RestEnvelopeVerdict::from_rest_pose_gate(None),
        RestEnvelopeVerdict::Unobserved
    );

    let mut cfg = ArmConfig::default();
    cfg.profile_id = Some("rs_rest_obs".into());
    cfg.dof = 2;
    cfg.joint_names = vec!["j1".into(), "j2".into()];
    cfg.torque_shadow_enabled = true;
    cfg.resting_pose = Some(armd::model::RestingPosePolicy {
        positions: Some(vec![0.0; 2]),
        ..armd::model::RestingPosePolicy::rebot_dm()
    });
    cfg.rest_pose_tolerance_rad = 0.05;

    let clock = Arc::new(MockClock::new());
    let (mut rt, hub) =
        ShadowRuntime::new_with_hub(&cfg, true, VendorKind::RobStride, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::RobStride,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync {
            live_is_torqued: true,
            live_stopped: true,
            ..Default::default()
        },
    );

    // Seed K=3 causal rest samples.
    let mut sid = 0u64;
    for seq in 1..=3u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        rt.enqueue_at(
            now,
            ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        for ch in 0..2u8 {
            sid += 1;
            rt.enqueue_at(
                now,
                ShadowInputKind::DriverObs(ShadowDriverObs::CausalSample {
                    channel: ch,
                    sample_id: sid,
                    stamp: RxStampKind::Valid {
                        rx_at: now,
                        drift_ns: 0,
                        live_post_settle: true,
                    },
                    decode_now: now,
                    position_rad: 0.0,
                    velocity_rad_s: Some(0.0),
                    temperature_c: Some(30.0),
                    reported_enabled: Some(true),
                    correlated_after_write_done: Some(now),
                    poll_issued: Some(now),
                    provenance: EvidenceProvenance::HardwareCausal,
                }),
            );
        }
    }
    rt.flush_and_drain_sync();
    assert_eq!(rt.state().unwrap().rest_windows[0].count, 3);
    assert_eq!(rt.state().unwrap().rest_windows[1].count, 3);

    // 2. Incomplete drain / quarantine (`PendingDrainOrWindow`) and stale (`StaleOrMissing`):
    //    MUST preserve rest_windows (NEVER reset), NEVER refuse an active `AwaitRestGate`,
    //    and MUST block premature disable authorization until live confirms!
    clock.advance(Duration::from_millis(10));
    rt.observe_rest_pose_gate(clock.now(), Some(RestPoseGateStatus::PendingDrainOrWindow));
    rt.flush_and_drain_sync();
    assert_eq!(
        rt.state().unwrap().groups[0].envelope_rest_verdict,
        Some(RestEnvelopeVerdict::PendingOrStale)
    );
    assert_eq!(
        rt.state().unwrap().rest_windows[0].count, 3,
        "PendingDrainOrWindow must NOT reset rest_windows"
    );

    // Request disable while live is PendingDrainOrWindow -> enters AwaitRestGate (NOT authorized, NOT refused).
    rt.enqueue_at(
        clock.now(),
        ShadowInputKind::DisableRequest {
            live_op_id: 1,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        },
    );
    rt.flush_and_drain_sync();
    assert!(
        matches!(
            rt.state().unwrap().groups[0].disable_tx.map(|t| t.phase),
            Some(armd::torque::DisablePhase::AwaitRestGate)
        ),
        "PendingDrainOrWindow must keep DisableRequest in AwaitRestGate (never prematurely authorize): {:?}",
        rt.state().unwrap().groups[0].disable_tx
    );

    // StaleOrMissing during AwaitRestGate -> MUST NOT take the refusal/reset path!
    clock.advance(Duration::from_millis(10));
    rt.observe_rest_pose_gate(clock.now(), Some(RestPoseGateStatus::StaleOrMissing));
    rt.flush_and_drain_sync();
    assert!(
        rt.state().unwrap().groups[0].disable_tx.is_some(),
        "StaleOrMissing must NOT cancel/refuse active AwaitRestGate disable_tx"
    );
    assert_eq!(
        rt.state().unwrap().rest_windows[0].count, 3,
        "StaleOrMissing must NOT reset rest_windows"
    );

    // Unobserved (`None`, e.g. estop release dispatching) -> records coverage gap, NEVER refuses/resets!
    clock.advance(Duration::from_millis(10));
    rt.observe_rest_pose_gate(clock.now(), None);
    rt.flush_and_drain_sync();
    assert_eq!(
        rt.state().unwrap().groups[0].envelope_rest_verdict,
        Some(RestEnvelopeVerdict::Unobserved)
    );
    assert!(rt.state().unwrap().groups[0].disable_tx.is_some());
    assert_eq!(rt.state().unwrap().rest_windows[0].count, 3);
    assert_eq!(
        hub.snapshot().coverage_gaps_by_kind.rest_gate_unobserved,
        1,
        "None rest_pose_gate must record rest_gate_unobserved coverage gap"
    );

    // Recovery -> Confirmed (`AtRest`) unblocks authorization cleanly on the next release!
    clock.advance(Duration::from_millis(10));
    let rec_at = clock.now();
    rt.observe_rest_pose_gate(rec_at, Some(RestPoseGateStatus::Confirmed));
    rt.enqueue_at(
        rec_at,
        ShadowInputKind::Release {
            release_seq: 4,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        },
    );
    rt.flush_and_drain_sync();
    assert_eq!(
        rt.state().unwrap().groups[0].envelope_rest_verdict,
        Some(RestEnvelopeVerdict::AtRest)
    );
    assert!(
        matches!(
            rt.state().unwrap().groups[0].disable_tx.map(|t| t.phase),
            Some(armd::torque::DisablePhase::AuthorizedForRelease { .. })
        ),
        "recovery to Confirmed must unblock AwaitRestGate -> AuthorizedForRelease: {:?}",
        rt.state().unwrap().groups[0].disable_tx
    );

    // Explicit `RefusedNonRest` (`NotAtRest`) DOES take the reset/refusal path!
    clock.advance(Duration::from_millis(10));
    rt.observe_rest_pose_gate(clock.now(), Some(RestPoseGateStatus::RefusedNonRest));
    rt.flush_and_drain_sync();
    assert_eq!(rt.state().unwrap().rest_windows[0].count, 0);
    assert!(
        rt.state().unwrap().groups[0].disable_tx.is_none(),
        "RefusedNonRest must cancel/refuse active disable_tx"
    );
    assert_eq!(hub.snapshot().unexplained_divergences_total, 0);

    // 3. Feetech internal dispatch gate: a stale earlier `Confirmed` endpoint sample MUST NOT
    //    suppress the `rest_gate_unobserved` coverage gap when the internal gate (`disable_write.rs:177`)
    //    defers on stale evidence; BOTH `DisableRequest` and `WriteDisableRequested` must report
    //    `ObservedUnchecked` / coverage gap, NEVER `Agrees`.
    {
        use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
        use armd::driver::{DisableKind, RestPoseEnvelope, StoppedDisableGate};
        use armd::model::JointState;
        use armd::protocol::feetech as ft_wire;
        use armd::rt_core::mailbox::MAX_DOF;
        use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
        use armd::torque::WriteKind;
        use armd::transport::{BoundedIoError, DriverClock, Transport, TransportError};
        use std::sync::atomic::{AtomicBool, AtomicU64};

        struct StaleGateFeetechBus {
            clock: Arc<MockClock>,
            rx: VecDeque<u8>,
        }
        impl StaleGateFeetechBus {
            fn handle_tx(&mut self, data: &[u8]) {
                if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                    let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                        let len = (params.len() + 2) as u8;
                        let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                        pkt.extend_from_slice(params);
                        let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                        pkt.push(!sum);
                        rx.extend(pkt);
                    };
                    if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                        let mut p = vec![0u8; data[6] as usize];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, data[2], &p);
                    } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                        let count = data[6] as usize;
                        for &sid in &data[7..data.len() - 1] {
                            let mut p = vec![0u8; count];
                            if p.len() >= 2 {
                                p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                            }
                            push_resp(&mut self.rx, sid, &p);
                        }
                    }
                }
            }
        }
        impl Transport for StaleGateFeetechBus {
            fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { self.handle_tx(d); Ok(d.len()) }
            fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> { self.handle_tx(d); Ok(()) }
            fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
                let n = b.len().min(self.rx.len());
                if n == 0 { return Err(TransportError::WouldBlock); }
                for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
                Ok(n)
            }
            fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
            fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
            fn supports_bounded_io(&self) -> bool { true }
            fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), BoundedIoError> { self.handle_tx(d); Ok(()) }
            fn write_bounded_fenced(&mut self, d: &[u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<(), BoundedIoError> {
                if !check() { return Err(BoundedIoError::Fenced); }
                self.write_bounded(d, dl)
            }
            fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, BoundedIoError> { self.try_read_nonblocking(b) }
            fn read_bounded_fenced(&mut self, b: &mut [u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<usize, BoundedIoError> {
                if !check() { return Err(BoundedIoError::Fenced); }
                self.read_bounded(b, dl)
            }
            fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, BoundedIoError> {
                let n = b.len().min(self.rx.len());
                for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
                Ok(n)
            }
            fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> { self.rx.clear(); Ok(()) }
            fn tx_outq_bytes(&self) -> Option<usize> { Some(0) }
        }

        let ft_cfg = build_feetech_6dof_config(true);
        let ft_clock = Arc::new(MockClock::new());
        let mut drv = FeetechArmDriver::new(
            StaleGateFeetechBus { clock: ft_clock.clone(), rx: VecDeque::new() },
            vec![1, 2, 3, 4, 5, 6],
        )
        .with_tx_echo(Some(false))
        .with_calibrated(true);
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
        drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
        let mut arm_joints = [0; MAX_DOF];
        for (i, slot) in arm_joints.iter_mut().enumerate().take(6) { *slot = i; }
        drv.set_stopped_disable_gate(StoppedDisableGate {
            safety_stopped: Arc::new(AtomicBool::new(true)),
            has_resting_pose: true,
            arm_joints,
            arm_joints_len: 6,
            rest_positions: [0.0; MAX_DOF],
            rest_pose_tolerance_rad: 0.05,
        });
        let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
        env.has_resting_pose = true;
        env.policy_valid = true;
        env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
        env.arm_joints_len = 6;
        env.rest_positions.fill(0.0);
        env.position_tolerances.fill(0.05);
        env.max_velocities.fill(0.5);
        env.max_total_deviation = 0.2;
        drv.set_rest_envelope(env);
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);

        let (mut ft_rt, ft_hub) =
            ShadowRuntime::new_with_hub(&ft_cfg, true, VendorKind::Feetech, true, Some(ft_clock.clone()));
        ft_rt.set_owner(ShadowOwner::Executor);
        ft_rt.reinit_for_driver_synced(
            &ft_cfg,
            VendorKind::Feetech,
            Some(ft_clock.clone()),
            armd::torque::shadow::LiveBootSync {
                live_is_torqued: true,
                live_stopped: true,
                ..Default::default()
            },
        );

        let mut states = vec![JointState::default(); 6];
        let mut scratch = Vec::with_capacity(6);
        for seq in 1..=4u64 {
            ft_clock.advance(Duration::from_millis(20));
            let now = ft_clock.now();
            let cutoff = now + Duration::from_millis(10);
            ft_rt.enqueue_at(now, ShadowInputKind::Release {
                release_seq: seq,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            });
            drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: cutoff, rx_remaining: 64, tx_remaining: 16 });
            let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
            let _ = drv.service_post_output();
            let _ = drv.read_cached_joint_states_into(&mut states);
            ft_rt.tap_driver_read_post_call(&mut drv, &states, 6);
            let _ = drv.end_release();
        }
        // Record a Confirmed endpoint sample into shadow before the evidence ages out.
        let gate_at_t0 = drv.rest_pose_gate_status();
        assert_eq!(gate_at_t0, RestPoseGateStatus::Confirmed);
        ft_rt.observe_rest_pose_gate(ft_clock.now(), Some(gate_at_t0));
        ft_rt.flush_and_drain_sync();
        assert_eq!(
            ft_rt.state().unwrap().groups[0].envelope_rest_verdict,
            Some(RestEnvelopeVerdict::AtRest),
            "shadow must hold the earlier Confirmed verdict before stale internal deferral"
        );

        // Advance past rest feedback_max_age WITHOUT refreshing observe_rest_pose_gate so
        // shadow still holds stale `AtRest` while Feetech's internal gate defers on stale evidence.
        ft_clock.advance(Duration::from_secs(2));
        let started_at = ft_clock.now();
        let cutoff = started_at + Duration::from_millis(12);
        ft_rt.enqueue_at(started_at, ShadowInputKind::Release {
            release_seq: 5,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        ft_rt.enqueue_at(started_at, ShadowInputKind::DisableRequest {
            live_op_id: 1,
            explicit_release_authorized: false,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        drv.begin_release(ReleaseIo { release_seq: 5, tx_cutoff: cutoff, rx_remaining: 64, tx_remaining: 16 });
        drv.tx_ext_mut().unwrap().set_disable_authority(None, None);
        drv.tx_ext_mut().unwrap().set_requested_disable_context(Some(
            armd::driver::ext::RequestedDisableContext {
                key: armd::driver::ext::RequestedDisableOpKey { owner_generation: 1, op_seq: 1 },
                attempt_id: 1,
                logical_started_at: started_at,
                attempt_started_at: started_at,
                owner_epoch: 0,
                lease_gen: None,
                stop_gen: Some(0),
                park: None,
            },
        ));
        let prev = drv.disable_dispatched_mask();
        let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64);
        assert!(matches!(res, Ok(armd::driver::TorqueProgress::Pending { .. })), "expected Pending on stale evidence: {res:?}");
        ft_rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::DisableRequested, prev, &res, 6, started_at);
        let _ = drv.service_post_output();
        assert_eq!(drv.disable_dispatched_mask(), 0, "Feetech internal gate must defer without wire dispatch on stale evidence");
        ft_rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::On, true, true);
        let _ = drv.end_release();
        ft_rt.flush_and_drain_sync();

        let ft_snap = ft_hub.snapshot();
        let req_row = ft_snap.comparisons_by_kind.get(ShadowEventKind::DisableRequest);
        let wr_row = ft_snap.comparisons_by_kind.get(ShadowEventKind::WriteDisableRequested);
        eprintln!(
            "S1_FEETECH_STALE_GATE: rest_gate_unobserved={} disable_request={:?} write_disable_requested={:?} unexplained={}",
            ft_snap.coverage_gaps_by_kind.rest_gate_unobserved,
            req_row,
            wr_row,
            ft_snap.unexplained_divergences_total,
        );
        assert_eq!(
            ft_rt.state().unwrap().groups[0].envelope_rest_verdict,
            Some(RestEnvelopeVerdict::AtRest),
            "stale earlier Confirmed verdict was still stored"
        );
        assert!(
            ft_snap.coverage_gaps_by_kind.rest_gate_unobserved >= 2,
            "stale Confirmed must NOT suppress Feetech internal-gate rest_gate_unobserved gap: {ft_snap:?}"
        );
        assert!(
            req_row.events >= 1
                && req_row.comparisons == 0
                && req_row.coverage_gaps >= 1
                && req_row.status == EventKindCoverageStatus::ObservedUnchecked,
            "DisableRequest must be ObservedUnchecked (never Agrees) on Feetech internal gate: {req_row:?}"
        );
        assert!(
            wr_row.events >= 1
                && wr_row.comparisons == 0
                && wr_row.coverage_gaps >= 1
                && wr_row.status == EventKindCoverageStatus::ObservedUnchecked,
            "WriteDisableRequested deferral must be ObservedUnchecked (never Agrees): {wr_row:?}"
        );
        assert_eq!(ft_snap.unexplained_divergences_total, 0);
    }
}

/// Redesign Item 2: Copy active enable absolute expiry (`self.rt.transition.expires`) for new
/// (500 ms / 750 ms) and reused attempts (preserving original expiry), return `None` on terminal
/// starts / unstored backends (marking unverified, NOT diverged), and add ZERO clock reads in
/// `tap_driver_torque_progress_post_call`.
#[test]
fn enable_expiry_new_reused_terminal() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::TorqueProgress;
    use armd::protocol::feetech as ft_wire;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use armd::transport::{BoundedIoError, DriverClock, Transport, TransportError};
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

    struct CountingClock {
        inner: Arc<MockClock>,
        reads: Arc<AtomicU64>,
    }
    impl CountingClock {
        fn new(inner: Arc<MockClock>) -> Self {
            Self {
                inner,
                reads: Arc::new(AtomicU64::new(0)),
            }
        }
        fn count(&self) -> u64 {
            self.reads.load(Ordering::Relaxed)
        }
    }
    impl DriverClock for CountingClock {
        fn clock_id(&self) -> u64 {
            self.inner.clock_id()
        }
        fn now(&self) -> Instant {
            self.reads.fetch_add(1, Ordering::Relaxed);
            self.inner.now()
        }
        fn sleep(&self, d: Duration) {
            self.inner.sleep(d);
        }
        fn yield_now(&self) {
            self.inner.yield_now();
        }
    }

    struct EnableTestBus {
        clock: Arc<CountingClock>,
        rx: VecDeque<u8>,
    }
    impl EnableTestBus {
        fn handle_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for EnableTestBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 {
                return Err(TransportError::WouldBlock);
            }
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_bounded_io(&self) -> bool {
            true
        }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), BoundedIoError> {
            self.handle_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(
            &mut self,
            d: &[u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<(), BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, BoundedIoError> {
            if !check() {
                return Err(BoundedIoError::Fenced);
            }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    let make_feetech = |qual: bool| {
        let base = Arc::new(MockClock::new());
        let cclock = Arc::new(CountingClock::new(base.clone()));
        let mut drv = FeetechArmDriver::new(
            EnableTestBus {
                clock: cclock.clone(),
                rx: VecDeque::new(),
            },
            vec![1, 2],
        )
        .with_tx_echo(Some(false))
        .with_calibrated(true);
        if qual {
            drv = drv.with_feetech_qualification();
            drv.testing_mark_startup_probe_complete();
        }
        drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
            Arc::new(AtomicU64::new(0)),
            Arc::new(AtomicU64::new(0)),
        ));
        drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
        drv.set_rt_mode(true);
        drv.set_shadow_enabled(true);
        (base, cclock, drv)
    };

    let mut cfg = ArmConfig::default();
    cfg.profile_id = Some("ft_en_2dof".into());
    cfg.dof = 2;
    cfg.joint_names = vec!["j1".into(), "j2".into()];
    cfg.torque_shadow_enabled = true;

    // (a) Non-qualification Feetech RT: new active enable stores t0 + 500ms; tap adds 0 clock reads!
    {
        let (base, cclock, mut drv) = make_feetech(false);
        // Seed valid feedback on all axes so non-qualification enable is admitted.
        let mut states = vec![armd::model::JointState::default(); 2];
        for seed_seq in 1..=2u64 {
            base.advance(Duration::from_millis(20));
            let t_seed = base.now();
            drv.begin_release(ReleaseIo {
                release_seq: seed_seq,
                tx_cutoff: t_seed + Duration::from_millis(10),
                rx_remaining: 32,
                tx_remaining: 8,
            });
            let _ = drv.read_joint_states_budgeted(&mut states, t_seed + Duration::from_millis(10), 32);
            let _ = drv.service_post_output();
            let _ = drv.end_release();
        }
        assert!(drv.is_feedback_valid(), "seed releases must populate valid feedback");

        let (mut rt, hub) = ShadowRuntime::new_with_hub(
            &cfg,
            true,
            VendorKind::Feetech,
            true,
            Some(base.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(ShadowOwner::Executor);

        base.advance(Duration::from_millis(20));
        let t0 = base.now();
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t0 + Duration::from_millis(10),
            rx_remaining: 32,
            tx_remaining: 8,
        });
        let started = drv.begin_torque_budgeted(true, 32);
        assert!(matches!(started, Ok(TorqueProgress::Pending { .. })), "expected Pending: {started:?}");

        // Copy active_enable_expires + enqueue EnableStart + tap_driver_torque_progress_post_call
        // MUST perform ZERO incremental clock reads on `cclock`!
        let reads_before = cclock.count();
        let exp_500 = drv.shadow_ext().unwrap().active_enable_expires();
        assert_eq!(exp_500, Some(t0 + Duration::from_millis(500)));
        rt.enqueue_at(
            t0,
            ShadowInputKind::EnableStart {
                live_op_id: 1,
                enable_deadline_at: exp_500,
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.tap_driver_torque_progress_post_call(&mut drv, WriteKind::Enable, 0, &started, 2, t0);
        assert_eq!(
            cclock.count(),
            reads_before,
            "active_enable_expires + EnableStart + tap_driver_torque_progress_post_call must add 0 clock reads"
        );
        let _ = drv.end_release();

        // Advance to 600 ms -> expires in both live & reducer (agree, 0 unexplained).
        for seq in 1..=30u64 {
            base.advance(Duration::from_millis(20));
            rt.enqueue_at(
                base.now(),
                ShadowInputKind::Release {
                    release_seq: seq,
                    live_intent: TorqueIntent::On,
                    live_is_torqued: false,
                    live_stopped: true,
                },
            );
        }
        rt.enqueue_at(
            base.now(),
            ShadowInputKind::HandshakeResult {
                live_op_id: 1,
                confirmed_mask: ChannelMask::EMPTY,
                outcome: HandshakeOutcome::Failed,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(snap.last_state.drive_state, DriveState::FailedHold);
        assert_eq!(snap.unexplained_divergences_total, 0);
        assert_eq!(snap.coverage_gaps_by_kind.enable_deadline_unobserved, 0);
    }

    // (b) Qualification Feetech RT: new active enable stores t0 + 750ms; REUSED attempt 300ms later
    //     keeps ORIGINAL expiry `t0 + 750ms` (NOT extended to `t0 + 1050ms`)!
    {
        let (base, cclock, mut drv) = make_feetech(true);
        let (mut rt, hub) = ShadowRuntime::new_with_hub(
            &cfg,
            true,
            VendorKind::Feetech,
            true,
            Some(base.clone() as Arc<dyn DriverClock>),
        );
        rt.set_owner(ShadowOwner::Executor);

        let t0 = base.now();
        drv.begin_release(ReleaseIo {
            release_seq: 1,
            tx_cutoff: t0 + Duration::from_millis(10),
            rx_remaining: 32,
            tx_remaining: 8,
        });
        let started1 = drv.begin_torque_budgeted(true, 32);
        assert!(matches!(started1, Ok(TorqueProgress::Pending { .. })));
        let orig_exp = drv.shadow_ext().unwrap().active_enable_expires();
        assert_eq!(orig_exp, Some(t0 + Duration::from_millis(750)));
        rt.enqueue_at(
            t0,
            ShadowInputKind::EnableStart {
                live_op_id: 10,
                enable_deadline_at: orig_exp,
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        let _ = drv.end_release();
        rt.flush_and_drain_sync();
        let orig_deadline_us = rt.state().unwrap().groups[0].enable_tx.unwrap().deadline_us;

        // Cancel attempt 10 pre-TX in supervisor/reducer while Feetech retains `self.rt.transition`.
        base.advance(Duration::from_millis(50));
        rt.enqueue_at(
            base.now(),
            ShadowInputKind::EnableCancelledPreTx {
                live_op_id: 10,
                live_intent: TorqueIntent::Off,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        assert!(rt.state().unwrap().groups[0].enable_tx.is_none());

        // 250 ms later (t0 + 300 ms): re-invoke `begin_torque_budgeted(true)` -> Feetech REUSES active transition!
        base.advance(Duration::from_millis(250));
        let t_reuse = base.now();
        drv.begin_release(ReleaseIo {
            release_seq: 2,
            tx_cutoff: t_reuse + Duration::from_millis(10),
            rx_remaining: 32,
            tx_remaining: 8,
        });
        let started2 = drv.begin_torque_budgeted(true, 32);
        assert!(matches!(started2, Ok(TorqueProgress::Pending { .. })));
        let reads_before = cclock.count();
        let reused_exp = drv.shadow_ext().unwrap().active_enable_expires();
        assert_eq!(
            reused_exp, orig_exp,
            "reused Feetech enable transition MUST preserve original expiry t0 + 750ms"
        );
        assert_eq!(cclock.count(), reads_before, "active_enable_expires must do 0 clock reads");
        let _ = drv.end_release();

        // Feed reused EnableStart with absolute `reused_exp` -> reducer keeps original deadline_us!
        rt.enqueue_at(
            t_reuse,
            ShadowInputKind::EnableStart {
                live_op_id: 11,
                enable_deadline_at: reused_exp,
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        assert_eq!(
            rt.state().unwrap().groups[0].enable_tx.unwrap().deadline_us,
            orig_deadline_us,
            "reducer must keep original absolute deadline on reused enable attempt"
        );

        // At t0 + 760ms (460ms after reuse): expires in both live & reducer (NOT waiting until t0 + 1050ms)!
        base.advance(Duration::from_millis(460));
        rt.enqueue_at(
            base.now(),
            ShadowInputKind::Release {
                release_seq: 3,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.enqueue_at(
            base.now(),
            ShadowInputKind::HandshakeResult {
                live_op_id: 11,
                confirmed_mask: ChannelMask::EMPTY,
                outcome: HandshakeOutcome::Failed,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(snap.last_state.drive_state, DriveState::FailedHold);
        assert_eq!(snap.unexplained_divergences_total, 0);
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::HandshakeResult)
                .status,
            EventKindCoverageStatus::Agrees
        );
    }

    // (c) Terminal start (no active transition -> `None`) / backend without stored expiry (`None`):
    //     reducer uses vendor default (500ms) and marks comparison UNVERIFIED (CoverageGap), NOT diverged!
    {
        let (_base, _cclock, drv) = make_feetech(true);
        // No active enable transition -> active_enable_expires() returns None.
        assert_eq!(drv.shadow_ext().unwrap().active_enable_expires(), None);

        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        let t0 = clock.now();
        rt.enqueue_at(
            t0,
            ShadowInputKind::EnableStart {
                live_op_id: 20,
                enable_deadline_at: None,
                live_refusal: None,
                live_intent: TorqueIntent::On,
                live_is_torqued: false,
                live_stopped: true,
            },
        );
        // Advance 600ms (> 500ms default) then live confirms: because deadline was unobserved (None),
        // comparator marks CoverageGap (enable_deadline_unobserved), NOT an unexplained divergence!
        for seq in 1..=30u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue_at(
                clock.now(),
                ShadowInputKind::Release {
                    release_seq: seq,
                    live_intent: TorqueIntent::On,
                    live_is_torqued: false,
                    live_stopped: true,
                },
            );
        }
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::HandshakeResult {
                live_op_id: 20,
                confirmed_mask: ChannelMask::from_count(2),
                outcome: HandshakeOutcome::Confirmed,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "unobserved enable deadline (None) must mark unverified, NOT diverged: {snap:?}"
        );
        assert!(
            snap.coverage_gaps_by_kind.enable_deadline_unobserved >= 2,
            "expected enable_deadline_unobserved coverage gaps on EnableStart + HandshakeResult: {snap:?}"
        );
    }
}

/// Redesign Item 3: Stop settle deadline, 3rd moving release, recalibration order, and idle expiry:
/// - stopped just before 100 ms (99 ms) -> clears (0 unexplained);
/// - stopped at exact 100 ms -> expires FIRST (1 OutcomeRefusalMismatch for original Stop);
/// - stopped after 100 ms (101 ms) -> expires (1 OutcomeRefusalMismatch);
/// - 3rd moving release (count >= 3) -> expires (2nd moving does NOT expire);
/// - recalibration cancels BEFORE 100 ms, expires FIRST AT/AFTER 100 ms;
/// - idle with NO releases -> injectable consumer clock expires at >= 100 ms and emits ONE report!
#[test]
fn stop_settle_deadline_tick_and_idle() {
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};

    let cfg = build_feetech_6dof_config(true);
    let make_moving = || {
        let clock = Arc::new(MockClock::new());
        let (mut rt, hub) =
            ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
        rt.set_owner(ShadowOwner::Executor);
        rt.reinit_for_driver_synced(
            &cfg,
            VendorKind::Feetech,
            Some(clock.clone()),
            armd::torque::shadow::LiveBootSync {
                live_is_torqued: true,
                live_stopped: false,
                ..Default::default()
            },
        );
        (clock, rt, hub)
    };

    // (a) Stopped release just before 100 ms (99_999 us) -> clears cleanly!
    {
        let (clock, mut rt, hub) = make_moving();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        clock.advance(Duration::from_micros(99_999));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Release {
                release_seq: 1,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.unexplained_divergences_total, 0,
            "stopped release at 99_999 us (< 100 ms) must clear cleanly: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind.get(ShadowEventKind::Stop).status,
            EventKindCoverageStatus::Agrees
        );
    }

    // (b) Stopped release at EXACT 100 ms (100_000 us) -> expires FIRST, emits ONE OutcomeRefusalMismatch!
    {
        let (clock, mut rt, hub) = make_moving();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        clock.advance(Duration::from_micros(100_000));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Release {
                release_seq: 1,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.taxonomy.outcome_refusal_mismatch, 1,
            "stopped release at exact 100_000 us must expire FIRST: {snap:?}"
        );
        assert_eq!(snap.comparisons_by_kind.get(ShadowEventKind::Stop).unexplained, 1);
    }

    // (c) Stopped release AFTER 100 ms (101 ms) -> expires, emits ONE OutcomeRefusalMismatch!
    {
        let (clock, mut rt, hub) = make_moving();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::LeaseLoss,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        clock.advance(Duration::from_millis(101));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Release {
                release_seq: 1,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: true,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(snap.taxonomy.outcome_refusal_mismatch, 1);
        assert_eq!(
            snap.comparisons_by_kind.get(ShadowEventKind::StopLeaseLoss).unexplained,
            1
        );
    }

    // (d) 3rd moving release expires (2nd moving does NOT expire yet; 4th does NOT double-emit)!
    {
        let (clock, mut rt, hub) = make_moving();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        for seq in 1..=2u64 {
            clock.advance(Duration::from_millis(20));
            rt.enqueue_at(
                clock.now(),
                ShadowInputKind::Release {
                    release_seq: seq,
                    live_intent: TorqueIntent::On,
                    live_is_torqued: true,
                    live_stopped: false,
                },
            );
        }
        rt.flush_and_drain_sync();
        assert_eq!(
            hub.snapshot().unexplained_divergences_total, 0,
            "2nd moving release (< 3) must NOT expire yet"
        );
        // 3rd moving release (60 ms) MUST expire and consume slot!
        clock.advance(Duration::from_millis(20));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Release {
                release_seq: 3,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        // 4th moving release MUST NOT emit a duplicate!
        clock.advance(Duration::from_millis(20));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Release {
                release_seq: 4,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(
            snap.taxonomy.outcome_refusal_mismatch, 1,
            "3rd moving release must expire once and consume slot: {snap:?}"
        );
        assert_eq!(snap.comparisons_by_kind.get(ShadowEventKind::Stop).unexplained, 1);
    }

    // (e) Recalibration cancels ONLY AFTER deadline check:
    //     - recalibration at 50 ms cancels cleanly (0 unexplained);
    //     - recalibration at 100 ms expires FIRST (1 OutcomeRefusalMismatch)!
    {
        let (clock, mut rt, hub) = make_moving();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        clock.advance(Duration::from_millis(50));
        rt.enqueue_at(clock.now(), ShadowInputKind::JointZeroRecalibrated);
        rt.flush_and_drain_sync();
        clock.advance(Duration::from_millis(100));
        hub.drain_now();
        assert_eq!(
            hub.snapshot().unexplained_divergences_total, 0,
            "recalibration before 100 ms must cancel pending stop cleanly"
        );
    }
    {
        let (clock, mut rt, hub) = make_moving();
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        clock.advance(Duration::from_millis(100));
        rt.enqueue_at(clock.now(), ShadowInputKind::JointZeroRecalibrated);
        rt.flush_and_drain_sync();
        assert_eq!(
            hub.snapshot().taxonomy.outcome_refusal_mismatch, 1,
            "recalibration at >= 100 ms must expire pending stop BEFORE cancelling"
        );
    }

    // (f) Idle with NO releases: injectable consumer clock stays clean at 99 ms, expires at 100 ms,
    //     and emits strictly ONE OutcomeRefusalMismatch across repeated worker drains!
    {
        let (clock, mut rt, hub) = make_moving();
        hub.set_consumer_clock_for_test(Some(clock.clone()), None);
        // Enqueue a moving Stop followed by a second moving LeaseLoss (oldest Stop must be kept!).
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::Stop,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        clock.advance(Duration::from_millis(30));
        rt.enqueue_at(
            clock.now(),
            ShadowInputKind::Stop {
                kind: StopKind::LeaseLoss,
                live_intent: TorqueIntent::On,
                live_is_torqued: true,
                live_stopped: false,
            },
        );
        rt.flush_and_drain_sync();
        assert_eq!(hub.snapshot().unexplained_divergences_total, 0);

        // At 99 ms after original Stop (NO releases): still pending (0 unexplained).
        clock.advance(Duration::from_millis(69));
        hub.drain_now();
        assert_eq!(hub.snapshot().unexplained_divergences_total, 0);

        // At 100 ms after original Stop (NO releases): idle drain expires original `Stop` ONCE!
        clock.advance(Duration::from_millis(1));
        hub.drain_now();
        // Repeated idle drains MUST NOT double-report!
        clock.advance(Duration::from_millis(200));
        hub.drain_now();
        hub.drain_now();

        let snap = hub.snapshot();
        assert_eq!(
            snap.taxonomy.outcome_refusal_mismatch, 1,
            "idle expiry with no releases must emit strictly ONE OutcomeRefusalMismatch: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind.get(ShadowEventKind::Stop).unexplained, 1,
            "expiry must attribute to oldest pending Stop, not newer LeaseLoss: {snap:?}"
        );
        assert_eq!(
            snap.comparisons_by_kind
                .get(ShadowEventKind::StopLeaseLoss)
                .unexplained,
            0
        );
    }
}

/// Final R4 Item 2: A transport failure (`Failed`) on Feetech requested disable MUST run normal
/// write comparison (NOT `RestGateUnobserved` / `ObservedUnchecked`), while an internal-gate
/// deferral (`Deferred`, tested in `rest_gate_observation_never_overstates_coverage`) remains
/// a `RestGateUnobserved` coverage gap.
#[test]
fn feetech_disable_transport_failure_keeps_normal_comparison() {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{DisableKind, RestPoseEnvelope, RestPoseGateStatus, StoppedDisableGate};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use armd::rt_core::mailbox::MAX_DOF;
    use armd::torque::shadow::{EventKindCoverageStatus, ShadowEventKind};
    use armd::torque::WriteKind;
    use armd::transport::{BoundedIoError, DriverClock, Transport, TransportError};
    use std::sync::atomic::{AtomicBool, AtomicU64};

    struct FailDisableFeetechBus {
        clock: Arc<MockClock>,
        rx: VecDeque<u8>,
        fail_torque_disable: bool,
    }
    impl FailDisableFeetechBus {
        fn handle_read_tx(&mut self, data: &[u8]) {
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_resp = |rx: &mut VecDeque<u8>, id: u8, params: &[u8]| {
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    let mut p = vec![0u8; data[6] as usize];
                    if p.len() >= 2 {
                        p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    push_resp(&mut self.rx, data[2], &p);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        let mut p = vec![0u8; count];
                        if p.len() >= 2 {
                            p[0..2].copy_from_slice(&2048u16.to_le_bytes());
                        }
                        push_resp(&mut self.rx, sid, &p);
                    }
                }
            }
        }
    }
    impl Transport for FailDisableFeetechBus {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { self.handle_read_tx(d); Ok(d.len()) }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> { self.handle_read_tx(d); Ok(()) }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = b.len().min(self.rx.len());
            if n == 0 { return Err(TransportError::WouldBlock); }
            for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        fn supports_bounded_io(&self) -> bool { true }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), BoundedIoError> {
            let is_torque_write = d.len() >= 7
                && d[0] == 0xFF
                && d[1] == 0xFF
                && (d[4] == ft_wire::INST_WRITE || d[4] == ft_wire::INST_SYNC_WRITE)
                && d[5] == ft_wire::REG_TORQUE_ENABLE;
            if self.fail_torque_disable && is_torque_write {
                return Err(BoundedIoError::TransportFault("SERIAL_TX_IO"));
            }
            self.handle_read_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(&mut self, d: &[u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<(), BoundedIoError> {
            if !check() { return Err(BoundedIoError::Fenced); }
            self.write_bounded(d, dl)
        }
        fn read_bounded(&mut self, b: &mut [u8], _: Instant) -> Result<usize, BoundedIoError> { self.try_read_nonblocking(b) }
        fn read_bounded_fenced(&mut self, b: &mut [u8], dl: Instant, check: &mut dyn FnMut() -> bool) -> Result<usize, BoundedIoError> {
            if !check() { return Err(BoundedIoError::Fenced); }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) { *x = self.rx.pop_front().unwrap(); }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> { self.rx.clear(); Ok(()) }
        fn tx_outq_bytes(&self) -> Option<usize> { Some(0) }
    }

    let cfg = build_feetech_6dof_config(true);
    let clock = Arc::new(MockClock::new());
    let mut drv = FeetechArmDriver::new(
        FailDisableFeetechBus { clock: clock.clone(), rx: VecDeque::new(), fail_torque_disable: true },
        vec![1, 2, 3, 4, 5, 6],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0))));
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    let mut arm_joints = [0; MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(6) { *slot = i; }
    drv.set_stopped_disable_gate(StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: 6,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    });
    let mut env = RestPoseEnvelope::from_config(&ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    env.arm_joints_len = 6;
    env.rest_positions.fill(0.0);
    env.position_tolerances.fill(0.05);
    env.max_velocities.fill(0.5);
    env.max_total_deviation = 0.2;
    drv.set_rest_envelope(env);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(true);

    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Feetech, true, Some(clock.clone()));
    rt.set_owner(ShadowOwner::Executor);
    rt.reinit_for_driver_synced(
        &cfg,
        VendorKind::Feetech,
        Some(clock.clone()),
        armd::torque::shadow::LiveBootSync { live_is_torqued: true, live_stopped: true, ..Default::default() },
    );

    let mut states = vec![JointState::default(); 6];
    for seq in 1..=4u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        rt.enqueue_at(now, ShadowInputKind::Release {
            release_seq: seq,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: true,
        });
        drv.begin_release(ReleaseIo { release_seq: seq, tx_cutoff: cutoff, rx_remaining: 64, tx_remaining: 16 });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 6);
        let _ = drv.end_release();
    }
    let gate = drv.rest_pose_gate_status();
    assert_eq!(gate, RestPoseGateStatus::Confirmed);
    rt.observe_rest_pose_gate(clock.now(), Some(gate));

    // Trigger Feetech requested disable whose wire write fails with a transport fault (`Failed`).
    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    let cutoff = started_at + Duration::from_millis(12);
    rt.enqueue_at(started_at, ShadowInputKind::Release {
        release_seq: 5,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    rt.enqueue_at(started_at, ShadowInputKind::DisableRequest {
        live_op_id: 1,
        explicit_release_authorized: false,
        live_refusal: None,
        live_intent: TorqueIntent::On,
        live_is_torqued: true,
        live_stopped: true,
    });
    drv.begin_release(ReleaseIo { release_seq: 5, tx_cutoff: cutoff, rx_remaining: 64, tx_remaining: 16 });
    drv.tx_ext_mut().unwrap().set_disable_authority(None, None);
    drv.tx_ext_mut().unwrap().set_requested_disable_context(Some(
        armd::driver::ext::RequestedDisableContext {
            key: armd::driver::ext::RequestedDisableOpKey { owner_generation: 1, op_seq: 1 },
            attempt_id: 1,
            logical_started_at: started_at,
            attempt_started_at: started_at,
            owner_epoch: 0,
            lease_gen: None,
            stop_gen: Some(0),
            park: None,
        },
    ));
    let prev = drv.disable_dispatched_mask();
    let begin_res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 64);
    assert!(begin_res.is_ok(), "begin_disable_torque_budgeted should schedule disable: {begin_res:?}");
    let post_res = drv.service_post_output();
    let err = post_res.expect_err("expected transport failure on Feetech disable write");
    let fail_progress: Result<armd::driver::TorqueProgress, armd::driver::ArmDriverError> = Err(err);
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &fail_progress,
        6,
        started_at,
    );
    let _ = drv.end_release();
    rt.flush_and_drain_sync();

    let snap = hub.snapshot();
    let wr_row = snap.comparisons_by_kind.get(ShadowEventKind::WriteDisableRequested);
    let req_row = snap.comparisons_by_kind.get(ShadowEventKind::DisableRequest);
    eprintln!(
        "R4_FEETECH_TRANSPORT_FAIL: rest_gate_unobserved={} disable_request={:?} write_disable_requested={:?} unexplained={}",
        snap.coverage_gaps_by_kind.rest_gate_unobserved,
        req_row,
        wr_row,
        snap.unexplained_divergences_total,
    );
    assert_eq!(drv.disable_dispatched_mask(), 0);
    assert_eq!(
        snap.coverage_gaps_by_kind.rest_gate_unobserved, 1,
        "only DisableRequest (not Failed WriteResult) may count as rest_gate_unobserved: {snap:?}"
    );
    assert!(
        wr_row.events == 1
            && wr_row.comparisons == 1
            && wr_row.coverage_gaps == 0
            && wr_row.unexplained == 0
            && wr_row.status == EventKindCoverageStatus::Agrees,
        "transport failure on Feetech disable must run normal comparison (not RestGateUnobserved): {wr_row:?}"
    );
    assert_eq!(snap.unexplained_divergences_total, 0);
}
