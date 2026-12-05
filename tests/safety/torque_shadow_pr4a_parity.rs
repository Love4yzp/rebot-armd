// TQ-PR4a Item 0: Four-driver (Damiao, Feetech, FashionStar, RobStride) ordered-wire and
// state-transition parity test pinned to a fixture generated from tag v1.6.6
// (tag commit 9eceb2df01a6b82a1d43c3e0d3d2bfe3f5a25867; code commit 83bd397d).
// Included from `tests/safety/torque_shadow.rs`.

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
struct Pr4aCanFrameRec {
    id: u32,
    extended: bool,
    data_hex: String,
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
struct Pr4aDriverTrace {
    /// Ordered CAN frames (`id`, `extended`, `data_hex`) for CAN families (empty for serial).
    can_frames: Vec<Pr4aCanFrameRec>,
    /// Ordered serial TX byte packets (lowercase hex) for serial families (empty for CAN).
    serial_packets_hex: Vec<String>,
    /// Ordered live state-transition checkpoints across stopped releases, disable/enable, and exit.
    transitions: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
struct Pr4aFourDriverParityFixture {
    v166_tag_commit: String,
    v166_code_commit: String,
    damiao_shadow_off: Pr4aDriverTrace,
    damiao_shadow_on: Pr4aDriverTrace,
    feetech_shadow_off: Pr4aDriverTrace,
    feetech_shadow_on: Pr4aDriverTrace,
    fashionstar_shadow_off: Pr4aDriverTrace,
    fashionstar_shadow_on: Pr4aDriverTrace,
    robstride_shadow_off: Pr4aDriverTrace,
    robstride_shadow_on: Pr4aDriverTrace,
}

fn pr4a_bytes_hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut s, "{b:02x}");
    }
    s
}

fn pr4a_norm_progress(
    res: Result<armd::driver::TorqueProgress, armd::driver::ArmDriverError>,
    anchor: Instant,
) -> String {
    match res {
        Ok(armd::driver::TorqueProgress::Done(o)) => format!("Ok(Done({o:?}))"),
        Ok(armd::driver::TorqueProgress::Pending { wake }) => format!(
            "Ok(Pending(+{}ms))",
            wake.saturating_duration_since(anchor).as_millis()
        ),
        Err(e) => format!("Err({e:?})"),
    }
}

fn pr4a_make_rest_gate(dof: usize) -> armd::driver::StoppedDisableGate {
    use armd::rt_core::mailbox::MAX_DOF;
    use std::sync::atomic::AtomicBool;
    let mut arm_joints = [0; MAX_DOF];
    for (i, slot) in arm_joints.iter_mut().enumerate().take(dof) {
        *slot = i;
    }
    armd::driver::StoppedDisableGate {
        safety_stopped: Arc::new(AtomicBool::new(true)),
        has_resting_pose: true,
        arm_joints,
        arm_joints_len: dof,
        rest_positions: [0.0; MAX_DOF],
        rest_pose_tolerance_rad: 0.05,
    }
}

fn pr4a_capture_damiao(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::{DisableKind, STOPPED_DISABLE_REQUEST_LIFETIME};
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let mut cfg = build_dm_config(shadow);
    cfg.damiao_gripper = None;
    let mut drv = build_dm_driver(bus.clone(), &cfg);
    drv.set_stopped_disable_gate(pr4a_make_rest_gate(6));
    drv.set_shadow_enabled(shadow);

    let (mut rt, _hub) =
        ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::Damiao, true, Some(clock.clone()));
    let mut transitions = Vec::new();

    // Stopped releases with rest-pose feedback
    for seq in 1..=3u64 {
        clock.advance(Duration::from_millis(20));
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        let read_ok = drv.read_joint_states().is_ok();
        rt.drain_from_driver(&mut drv);
        transitions.push(format!(
            "rel={seq}:read_ok={read_ok}:gate={:?}:en={}",
            drv.rest_pose_gate_status(),
            drv.is_enabled()
        ));
    }

    // Requested disable within deadline
    let started_at = clock.now();
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0);
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        6,
        clock.now(),
    );
    transitions.push(format!(
        "disable_req:res={}:dis_mask={:#x}:en={}",
        pr4a_norm_progress(res, started_at),
        drv.disable_dispatched_mask(),
        drv.is_enabled()
    ));

    // Deadline-edge expired disable request
    let stale_started = started_at;
    clock.advance(STOPPED_DISABLE_REQUEST_LIFETIME + Duration::from_millis(10));
    let prev2 = drv.disable_dispatched_mask();
    let res2 = drv.begin_disable_torque_budgeted(
        DisableKind::DisableRequested {
            started_at: stale_started,
        },
        0,
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev2,
        &res2,
        6,
        clock.now(),
    );
    transitions.push(format!(
        "disable_expired:res={}:dis_mask={:#x}",
        pr4a_norm_progress(res2, stale_started),
        drv.disable_dispatched_mask()
    ));

    // Protective disable (exit)
    let exit_at = clock.now();
    let prev3 = drv.disable_dispatched_mask();
    let res3 = drv.begin_disable_torque_budgeted(
        DisableKind::DisableProtective {
            reason: armd::driver::DisableProtectiveReason::ProcessExit,
        },
        0,
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableProtective,
        prev3,
        &res3,
        6,
        exit_at,
    );
    transitions.push(format!(
        "exit_protective:res={}:dis_mask={:#x}:en={}",
        pr4a_norm_progress(res3, exit_at),
        drv.disable_dispatched_mask(),
        drv.is_enabled()
    ));

    let frames = bus.with(|s| {
        s.tx_log
            .iter()
            .map(|f| Pr4aCanFrameRec {
                id: f.id,
                extended: f.is_extended,
                data_hex: pr4a_bytes_hex(&f.data[..usize::from(f.dlc)]),
            })
            .collect()
    });
    drop(drv);
    drop(rt);
    Pr4aDriverTrace {
        can_frames: frames,
        serial_packets_hex: Vec::new(),
        transitions,
    }
}

fn pr4a_capture_feetech(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::DisableKind;
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use std::sync::atomic::{AtomicBool, AtomicU64};

    struct ParityFt {
        clock: Arc<MockClock>,
        tx: Arc<Mutex<Vec<Vec<u8>>>>,
        rx: VecDeque<u8>,
    }
    impl ParityFt {
        fn handle_tx(&mut self, data: &[u8]) {
            self.tx.lock().unwrap().push(data.to_vec());
            if data.len() >= 6 && data[0] == 0xFF && data[1] == 0xFF {
                let push_pos = |rx: &mut VecDeque<u8>, id: u8, count: usize| {
                    let mut params = vec![0u8; count];
                    if count >= 2 {
                        params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    }
                    let len = (params.len() + 2) as u8;
                    let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                    pkt.extend_from_slice(&params);
                    let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                    pkt.push(!sum);
                    rx.extend(pkt);
                };
                if data[4] == ft_wire::INST_READ && data.len() >= 7 {
                    push_pos(&mut self.rx, data[2], data[6] as usize);
                } else if data[4] == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                    let count = data[6] as usize;
                    for &sid in &data[7..data.len() - 1] {
                        push_pos(&mut self.rx, sid, count);
                    }
                }
            }
        }
    }
    impl Transport for ParityFt {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            if self.rx.is_empty() {
                return Err(TransportError::WouldBlock);
            }
            let n = b.len().min(self.rx.len());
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
        fn write_bounded(
            &mut self,
            d: &[u8],
            _: Instant,
        ) -> Result<(), armd::transport::BoundedIoError> {
            self.handle_tx(d);
            Ok(())
        }
        fn write_bounded_fenced(
            &mut self,
            d: &[u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<(), armd::transport::BoundedIoError> {
            if !check() {
                return Err(armd::transport::BoundedIoError::Fenced);
            }
            self.write_bounded(d, dl)
        }
        fn read_bounded(
            &mut self,
            b: &mut [u8],
            _: Instant,
        ) -> Result<usize, armd::transport::BoundedIoError> {
            self.try_read_nonblocking(b)
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, armd::transport::BoundedIoError> {
            if !check() {
                return Err(armd::transport::BoundedIoError::Fenced);
            }
            self.read_bounded(b, dl)
        }
        fn try_read_nonblocking(
            &mut self,
            b: &mut [u8],
        ) -> Result<usize, armd::transport::BoundedIoError> {
            let n = b.len().min(self.rx.len());
            for x in b.iter_mut().take(n) {
                *x = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> {
            Some(0)
        }
    }

    let clock = Arc::new(MockClock::new());
    let tx = Arc::new(Mutex::new(Vec::new()));
    let mut drv = FeetechArmDriver::new(
        ParityFt {
            clock: clock.clone(),
            tx: tx.clone(),
            rx: VecDeque::new(),
        },
        vec![1, 2],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    drv.set_stopped_disable_gate(pr4a_make_rest_gate(2));
    let mut env = armd::driver::RestPoseEnvelope::from_config(&ArmConfig::default());
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..2].copy_from_slice(&[0, 1]);
    env.arm_joints_len = 2;
    env.rest_positions.fill(0.0);
    env.position_tolerances.fill(0.05);
    env.max_total_deviation = 0.2;
    drv.set_rest_envelope(env);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(shadow);

    let cfg = build_feetech_6dof_config(shadow);
    let (mut rt, _hub) =
        ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::Feetech, true, Some(clock.clone()));
    let mut states = vec![JointState::default(); 2];
    let mut scratch = Vec::with_capacity(2);
    let mut transitions = Vec::new();

    for seq in 1..=3u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 8,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 2);
        let _ = drv.end_release();
        transitions.push(format!(
            "rel={seq}:gate={:?}:en_mask={:#x}:dis_mask={:#x}",
            drv.rest_pose_gate_status(),
            drv.shadow_ext().unwrap().enable_dispatched_mask(),
            drv.disable_dispatched_mask()
        ));
    }

    // Stopped requested disable + post_output + exit
    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    let cutoff = started_at + Duration::from_millis(12);
    drv.begin_release(ReleaseIo {
        release_seq: 4,
        tx_cutoff: cutoff,
        rx_remaining: 64,
        tx_remaining: 8,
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
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        2,
        started_at,
    );
    let post_ok = drv.service_post_output().is_ok();
    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 2, TorqueIntent::Off, false, true);
    let _ = drv.end_release();
    transitions.push(format!(
        "disable_req:res={}:post_ok={post_ok}:dis_mask={:#x}",
        pr4a_norm_progress(res, started_at),
        drv.disable_dispatched_mask()
    ));

    // Exit protective release
    clock.advance(Duration::from_millis(20));
    let exit_at = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: exit_at + Duration::from_millis(12),
        rx_remaining: 64,
        tx_remaining: 8,
    });
    let prev2 = drv.disable_dispatched_mask();
    let res2 = drv.begin_disable_torque_budgeted(
        DisableKind::DisableProtective {
            reason: armd::driver::DisableProtectiveReason::ProcessExit,
        },
        64,
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableProtective,
        prev2,
        &res2,
        2,
        exit_at,
    );
    let post2_ok = drv.service_post_output().is_ok();
    let _ = drv.end_release();
    transitions.push(format!(
        "exit_protective:res={}:post_ok={post2_ok}:dis_mask={:#x}",
        pr4a_norm_progress(res2, exit_at),
        drv.disable_dispatched_mask()
    ));

    let packets = tx
        .lock()
        .unwrap()
        .iter()
        .map(|p| pr4a_bytes_hex(p))
        .collect();
    drop(drv);
    drop(rt);
    Pr4aDriverTrace {
        can_frames: Vec::new(),
        serial_packets_hex: packets,
        transitions,
    }
}

fn pr4a_capture_fashionstar(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::{DisableKind, FashionStarArmDriver};
    use armd::protocol::fashionstar as fs_wire;
    use std::sync::atomic::AtomicU64;

    struct ParityFs {
        clock: Arc<MockClock>,
        tx: Arc<Mutex<Vec<Vec<u8>>>>,
        input: Vec<u8>,
    }
    impl ParityFs {
        fn read_once(&mut self, out: &mut [u8]) -> Result<usize, TransportError> {
            let n = out.len().min(self.input.len());
            out[..n].copy_from_slice(&self.input[..n]);
            self.input.drain(..n);
            Ok(n)
        }
        fn submit(&mut self, pkt: &[u8]) -> Result<usize, TransportError> {
            self.tx.lock().unwrap().push(pkt.to_vec());
            if pkt.len() >= 5 && pkt[2] == fs_wire::CMD_QUERY_SERVO_ANGLE {
                self.input.extend(fs_wire::build_packet_with_header(
                    fs_wire::FASHIONSTAR_RESPONSE_HEADER,
                    pkt[4],
                    fs_wire::CMD_QUERY_SERVO_ANGLE,
                    &0_i16.to_le_bytes(),
                ));
            }
            Ok(pkt.len())
        }
        fn recover(&mut self) -> Result<bool, TransportError> {
            self.input.clear();
            Ok(true)
        }
    }
    impl Transport for ParityFs {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            Ok(d.len())
        }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> {
            Ok(())
        }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> {
            Err(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
    }

    let clock = Arc::new(MockClock::new());
    let tx = Arc::new(Mutex::new(Vec::new()));
    let mut drv = FashionStarArmDriver::new(
        ParityFs {
            clock: clock.clone(),
            tx: tx.clone(),
            input: Vec::new(),
        },
        vec![1, 2],
    )
    .with_bounded_serial_io(ParityFs::read_once, ParityFs::submit, ParityFs::recover);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_stopped_disable_gate(pr4a_make_rest_gate(2));
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(shadow);

    let cfg = build_dm_config(shadow);
    let (mut rt, _hub) = ShadowRuntime::new_with_hub(
        &cfg,
        shadow,
        VendorKind::FashionStar,
        true,
        Some(clock.clone()),
    );
    let mut states = Vec::with_capacity(2);
    let mut transitions = Vec::new();

    for seq in 1..=4u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(10);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 16);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 2);
        let _ = drv.end_release();
        transitions.push(format!(
            "rel={seq}:gate={:?}:dis_mask={:#x}",
            drv.rest_pose_gate_status(),
            drv.disable_dispatched_mask()
        ));
    }

    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: started_at + Duration::from_millis(12),
        rx_remaining: 16,
        tx_remaining: 16,
    });
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0);
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        2,
        started_at,
    );
    let _ = drv.end_release();
    transitions.push(format!(
        "disable_req:res={}:dis_mask={:#x}",
        pr4a_norm_progress(res, started_at),
        drv.disable_dispatched_mask()
    ));

    clock.advance(Duration::from_millis(20));
    let exit_at = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 6,
        tx_cutoff: exit_at + Duration::from_millis(12),
        rx_remaining: 16,
        tx_remaining: 16,
    });
    let prev2 = drv.disable_dispatched_mask();
    let res2 = drv.begin_disable_torque_budgeted(
        DisableKind::DisableProtective {
            reason: armd::driver::DisableProtectiveReason::ProcessExit,
        },
        0,
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableProtective,
        prev2,
        &res2,
        2,
        exit_at,
    );
    let _ = drv.end_release();
    transitions.push(format!(
        "exit_protective:res={}:dis_mask={:#x}",
        pr4a_norm_progress(res2, exit_at),
        drv.disable_dispatched_mask()
    ));

    let packets = tx
        .lock()
        .unwrap()
        .iter()
        .map(|p| pr4a_bytes_hex(p))
        .collect();
    drop(drv);
    drop(rt);
    Pr4aDriverTrace {
        can_frames: Vec::new(),
        serial_packets_hex: packets,
        transitions,
    }
}

fn pr4a_capture_robstride(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::DisableKind;
    use armd::protocol::robstride as rs_wire;
    use std::sync::atomic::AtomicU64;

    struct ParityRsCan {
        clock: Arc<MockClock>,
        tx: Arc<Mutex<Vec<CanFrame>>>,
        rx: VecDeque<(CanFrame, Instant)>,
    }
    impl CanTransport for ParityRsCan {
        fn transmit(&mut self, f: &CanFrame) -> Result<(), TransportError> {
            self.tx.lock().unwrap().push(*f);
            Ok(())
        }
        fn receive(&mut self) -> Result<CanFrame, TransportError> {
            self.receive_with_rx_time().map(|(f, _)| f)
        }
        fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
            self.rx
                .pop_front()
                .map(|(f, at)| (f, Some(CanRxTime::Monotonic(at))))
                .ok_or(TransportError::WouldBlock)
        }
        fn flush(&mut self) -> Result<(), TransportError> {
            Ok(())
        }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_nonblocking_rt(&self) -> bool {
            true
        }
        fn supports_bounded_flush(&self) -> bool {
            true
        }
        fn flush_is_noop(&self) -> bool {
            true
        }
    }
    let rs_fb = |id: u8| {
        CanFrame::new_extended(
            rs_wire::build_feedback_extended_id(0, id, 0xFD),
            &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
        )
        .unwrap()
    };

    let clock = Arc::new(MockClock::new());
    let tx = Arc::new(Mutex::new(Vec::new()));
    let mut drv = RobStrideArmDriver::new(
        ParityRsCan {
            clock: clock.clone(),
            tx: tx.clone(),
            rx: VecDeque::new(),
        },
        vec![1, 2],
    );
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_stopped_disable_gate(pr4a_make_rest_gate(2));
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(shadow);

    let cfg = build_dm_config(shadow);
    let (mut rt, _hub) =
        ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::RobStride, true, Some(clock.clone()));
    let mut states = Vec::with_capacity(2);
    let mut transitions = Vec::new();

    for seq in 1..=4u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: now + Duration::from_millis(10),
            rx_remaining: 16,
            tx_remaining: 8,
        });
        drv.can_mut().rx.push_back((rs_fb(1), now));
        drv.can_mut().rx.push_back((rs_fb(2), now));
        let _ = drv.read_joint_states_budgeted(&mut states, now + Duration::from_millis(10), 16);
        rt.tap_driver_read_post_call(&mut drv, &states, 2);
        let _ = drv.end_release();
        transitions.push(format!(
            "rel={seq}:gate={:?}:dis_mask={:#x}",
            drv.rest_pose_gate_status(),
            drv.disable_dispatched_mask()
        ));
    }

    clock.advance(Duration::from_millis(20));
    let started_at = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 5,
        tx_cutoff: started_at + Duration::from_millis(12),
        rx_remaining: 64,
        tx_remaining: 16,
    });
    let prev = drv.disable_dispatched_mask();
    let res = drv.begin_disable_torque_budgeted(DisableKind::DisableRequested { started_at }, 0);
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableRequested,
        prev,
        &res,
        2,
        started_at,
    );
    let _ = drv.end_release();
    transitions.push(format!(
        "disable_req:res={}:dis_mask={:#x}",
        pr4a_norm_progress(res, started_at),
        drv.disable_dispatched_mask()
    ));

    clock.advance(Duration::from_millis(20));
    let exit_at = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 6,
        tx_cutoff: exit_at + Duration::from_millis(12),
        rx_remaining: 64,
        tx_remaining: 16,
    });
    let prev2 = drv.disable_dispatched_mask();
    let res2 = drv.begin_disable_torque_budgeted(
        DisableKind::DisableProtective {
            reason: armd::driver::DisableProtectiveReason::ProcessExit,
        },
        0,
    );
    rt.tap_driver_torque_progress_post_call(
        &mut drv,
        WriteKind::DisableProtective,
        prev2,
        &res2,
        2,
        exit_at,
    );
    let _ = drv.end_release();
    transitions.push(format!(
        "exit_protective:res={}:dis_mask={:#x}",
        pr4a_norm_progress(res2, exit_at),
        drv.disable_dispatched_mask()
    ));

    let frames = tx
        .lock()
        .unwrap()
        .iter()
        .map(|f| Pr4aCanFrameRec {
            id: f.id,
            extended: f.is_extended,
            data_hex: pr4a_bytes_hex(&f.data[..usize::from(f.dlc)]),
        })
        .collect();
    drop(drv);
    drop(rt);
    Pr4aDriverTrace {
        can_frames: frames,
        serial_packets_hex: Vec::new(),
        transitions,
    }
}

fn pr4a_capture_four_driver_fixture() -> Pr4aFourDriverParityFixture {
    Pr4aFourDriverParityFixture {
        v166_tag_commit: "9eceb2df01a6b82a1d43c3e0d3d2bfe3f5a25867".into(),
        v166_code_commit: "83bd397d".into(),
        damiao_shadow_off: pr4a_capture_damiao(false),
        damiao_shadow_on: pr4a_capture_damiao(true),
        feetech_shadow_off: pr4a_capture_feetech(false),
        feetech_shadow_on: pr4a_capture_feetech(true),
        fashionstar_shadow_off: pr4a_capture_fashionstar(false),
        fashionstar_shadow_on: pr4a_capture_fashionstar(true),
        robstride_shadow_off: pr4a_capture_robstride(false),
        robstride_shadow_on: pr4a_capture_robstride(true),
    }
}

#[test]
fn pr4a_four_driver_wire_and_state_parity_matches_v166_fixture() {
    let actual = pr4a_capture_four_driver_fixture();
    assert_eq!(actual.damiao_shadow_on, actual.damiao_shadow_off, "Damiao shadow on vs off diverged");
    assert_eq!(actual.feetech_shadow_on, actual.feetech_shadow_off, "Feetech shadow on vs off diverged");
    assert_eq!(actual.fashionstar_shadow_on, actual.fashionstar_shadow_off, "FashionStar shadow on vs off diverged");
    assert_eq!(actual.robstride_shadow_on, actual.robstride_shadow_off, "RobStride shadow on vs off diverged");
    assert!(!actual.damiao_shadow_on.can_frames.is_empty(), "Damiao fixture must capture wire frames");
    assert!(!actual.feetech_shadow_on.serial_packets_hex.is_empty(), "Feetech fixture must capture wire bytes");
    assert!(!actual.fashionstar_shadow_on.serial_packets_hex.is_empty(), "FashionStar fixture must capture wire bytes");
    assert!(!actual.robstride_shadow_on.can_frames.is_empty(), "RobStride fixture must capture wire frames");

    if let Ok(out_path) = std::env::var("ARMD_GENERATE_V166_PARITY_FIXTURE") {
        let json = serde_json::to_string_pretty(&actual).expect("serialize v1.6.6 parity fixture");
        if let Some(parent) = std::path::Path::new(&out_path).parent() {
            std::fs::create_dir_all(parent).expect("create fixture dir");
        }
        std::fs::write(&out_path, format!("{json}\n")).expect("write v1.6.6 parity fixture");
        return;
    }

    let raw = include_str!("../fixtures/torque_pr4a_v166_wire_parity.json");
    let expected: Pr4aFourDriverParityFixture =
        serde_json::from_str(raw).expect("parse v1.6.6 parity fixture");
    assert_eq!(expected.v166_tag_commit, "9eceb2df01a6b82a1d43c3e0d3d2bfe3f5a25867");
    assert_eq!(actual.damiao_shadow_off, expected.damiao_shadow_off, "Damiao (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.damiao_shadow_on, expected.damiao_shadow_on, "Damiao (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.feetech_shadow_off, expected.feetech_shadow_off, "Feetech (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.feetech_shadow_on, expected.feetech_shadow_on, "Feetech (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.fashionstar_shadow_off, expected.fashionstar_shadow_off, "FashionStar (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.fashionstar_shadow_on, expected.fashionstar_shadow_on, "FashionStar (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.robstride_shadow_off, expected.robstride_shadow_off, "RobStride (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.robstride_shadow_on, expected.robstride_shadow_on, "RobStride (shadow on) wire/state drifted from v1.6.6");
}
