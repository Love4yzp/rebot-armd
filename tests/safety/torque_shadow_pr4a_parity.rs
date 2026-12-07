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
struct Pr4aParityFixtureHeader {
    tag: String,
    tag_commit: String,
    generated_by: String,
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
struct Pr4aFourDriverParityFixture {
    header: Pr4aParityFixtureHeader,
    damiao_shadow_off: Pr4aDriverTrace,
    damiao_shadow_on: Pr4aDriverTrace,
    feetech_shadow_off: Pr4aDriverTrace,
    feetech_shadow_on: Pr4aDriverTrace,
    fashionstar_shadow_off: Pr4aDriverTrace,
    fashionstar_shadow_on: Pr4aDriverTrace,
    robstride_shadow_off: Pr4aDriverTrace,
    robstride_shadow_on: Pr4aDriverTrace,
    damiao_prod_enable_shadow_off: Pr4aDriverTrace,
    damiao_prod_enable_shadow_on: Pr4aDriverTrace,
    executor_exit_shadow_off: Pr4aDriverTrace,
    executor_exit_shadow_on: Pr4aDriverTrace,
    feetech_6axis_enable_and_scheduled_shutdown_shadow_off: Pr4aDriverTrace,
    feetech_6axis_enable_and_scheduled_shutdown_shadow_on: Pr4aDriverTrace,
    fashionstar_prod_enable_shadow_off: Pr4aDriverTrace,
    fashionstar_prod_enable_shadow_on: Pr4aDriverTrace,
    robstride_prod_enable_shadow_off: Pr4aDriverTrace,
    robstride_prod_enable_shadow_on: Pr4aDriverTrace,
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

fn pr4a_capture_damiao_prod_enable(shadow: bool) -> Pr4aDriverTrace {
    // Production SupervisorInner entry points (NO preset stopped gate):
    // cold boot -> enable_torque -> rest window -> disable_torque -> re-enable_torque.
    let clock = Arc::new(MockClock::new());
    let bus = FakeCan::new(clock.clone());
    let mut cfg = build_dm_config(shadow);
    cfg.damiao_gripper = None;
    let drv = build_dm_driver(bus.clone(), &cfg);
    let mut inner = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    inner.lease_enabled = false;
    let mut transitions = Vec::new();

    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    inner.tick_control(0.02);
    transitions.push(format!(
        "cold:torqued={}:intent={:?}:stopped={}",
        inner.is_torqued,
        inner.torque_intent,
        inner.safety.state().is_stopped()
    ));

    let st1 = inner.current_admission_stamp();
    let adm1 = inner.check_admission(st1).expect("cold admission");
    let en1 = SupervisorInner::enable_torque(adm1);
    transitions.push(format!(
        "enable1:ok={}:torqued={}:intent={:?}",
        en1.is_ok(),
        inner.is_torqued,
        inner.torque_intent
    ));

    for tick in 1..=4u32 {
        clock.advance(Duration::from_millis(25));
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        inner.tick_control(0.02);
        transitions.push(format!("rest_tick={tick}:torqued={}", inner.is_torqued));
    }

    let dis = inner.disable_torque();
    transitions.push(format!(
        "disable_req:ok={}:torqued={}:pending={}",
        dis.is_ok(),
        inner.is_torqued,
        inner.disable_pending
    ));
    for tick in 1..=6u32 {
        clock.advance(Duration::from_millis(25));
        bus.with(|s| s.push_all_feedback());
        inner.tick_control(0.02);
        transitions.push(format!(
            "dis_tick={tick}:torqued={}:pending={}",
            inner.is_torqued, inner.disable_pending
        ));
    }

    clock.advance(Duration::from_millis(25));
    bus.with(|s| s.push_all_feedback());
    inner.tick_control(0.02);
    let st2 = inner.current_admission_stamp();
    let adm2 = inner.check_admission(st2).expect("re-enable admission");
    let en2 = SupervisorInner::enable_torque(adm2);
    transitions.push(format!(
        "enable2:ok={}:torqued={}:intent={:?}",
        en2.is_ok(),
        inner.is_torqued,
        inner.torque_intent
    ));

    inner.test_flush_and_drain_torque_shadow();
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
    drop(inner);
    Pr4aDriverTrace {
        can_frames: frames,
        serial_packets_hex: Vec::new(),
        transitions,
    }
}

fn pr4a_capture_executor_exit(shadow: bool) -> Pr4aDriverTrace {
    use armd::rt_core::executor::ExecutorClock;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Condvar;

    struct ParityExecClockState {
        now_ns: u64,
        parked_target_ns: Option<u64>,
    }
    struct ParityExecClock {
        clock: Arc<MockClock>,
        state: Mutex<ParityExecClockState>,
        cv: Condvar,
    }
    impl ParityExecClock {
        fn new(clock: Arc<MockClock>) -> Self {
            Self {
                clock,
                state: Mutex::new(ParityExecClockState {
                    now_ns: 0,
                    parked_target_ns: None,
                }),
                cv: Condvar::new(),
            }
        }
        fn wait_parked(&self) -> u64 {
            let mut g = self.state.lock().unwrap();
            while g.parked_target_ns.is_none() {
                g = self.cv.wait(g).unwrap();
            }
            g.parked_target_ns.unwrap()
        }
        fn step_one_wake(&self) {
            let mut g = self.state.lock().unwrap();
            while g.parked_target_ns.is_none() {
                g = self.cv.wait(g).unwrap();
            }
            let target = g.parked_target_ns.unwrap();
            let delta = target.saturating_sub(g.now_ns);
            if delta > 0 {
                self.clock.advance(Duration::from_nanos(delta));
                g.now_ns = target;
            }
            g.parked_target_ns = None;
            self.cv.notify_all();
            while g.parked_target_ns.is_none() {
                g = self.cv.wait(g).unwrap();
            }
        }
    }
    impl ExecutorClock for ParityExecClock {
        fn now(&self) -> Instant {
            self.clock.now()
        }
        fn now_ns(&self) -> u64 {
            self.state.lock().unwrap().now_ns
        }
        fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
            let mut g = self.state.lock().unwrap();
            if g.now_ns >= target_ns {
                return false;
            }
            g.parked_target_ns = Some(target_ns);
            self.cv.notify_all();
            while g.now_ns < target_ns && !stop.load(Ordering::Acquire) {
                g = self.cv.wait(g).unwrap();
            }
            g.parked_target_ns = None;
            true
        }
        fn sleep(&self, dur: Duration, _stop: &AtomicBool) {
            let mut g = self.state.lock().unwrap();
            let ns = dur.as_nanos().min(u128::from(u64::MAX)) as u64;
            self.clock.advance(dur);
            g.now_ns = g.now_ns.saturating_add(ns);
        }
        fn wake(&self) {
            let _g = self.state.lock().unwrap();
            self.cv.notify_all();
        }
    }

    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .expect("build tokio rt");
    let clock = Arc::new(MockClock::new());
    let exec_clock = Arc::new(ParityExecClock::new(clock.clone()));
    let bus = FakeCan::new(clock.clone());
    let mut cfg = build_dm_config(shadow);
    cfg.damiao_gripper = None;
    let drv = build_dm_driver(bus.clone(), &cfg);

    let (handle, sup) = rt.block_on(async {
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_driver(Box::new(drv)).await;
        {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            inner.register_live_connection(1).unwrap();
        }
        sup.start_dispatcher().unwrap();
        let handle = sup
            .start_executor_with_hooks(
                ExecutorConfig::for_tests(Duration::from_millis(20)),
                PersistTestHooks {
                    clock: Some(exec_clock.clone()),
                    ..PersistTestHooks::default()
                },
            )
            .await
            .expect("start executor");
        (handle, sup)
    });

    let mut transitions = Vec::new();
    let _ = exec_clock.wait_parked();

    // Release 1: cold boot feedback (no preset stopped gate).
    bus.with(|s| {
        s.set_pose(&[0.0; 7]);
        s.push_all_feedback();
    });
    exec_clock.step_one_wake();
    let snap0 = rt.block_on(sup.fresh_snapshot(None)).expect("cold snapshot");
    transitions.push(format!(
        "exec_cold:torqued={}:estop={}",
        snap0.owner.is_torqued,
        snap0.owner.e_stop_latched
    ));

    // Production RT broker TorqueOn enable.
    let ep = snap0.owner.epoch;
    let submit_ok = handle
        .broker()
        .lock()
        .unwrap()
        .submit(
            ClientId(1),
            1,
            Authority {
                lease_generation: 0,
                epoch: ep,
                stop_generation: 0,
                config_revision: 0,
                parent_generation: 0,
            },
            clock.now() + Duration::from_secs(5),
            Submit::Transition(TransitionOp::TorqueOn),
        )
        .is_ok();
    assert!(submit_ok, "executor TorqueOn submit must succeed");

    let mut enabled_step = None;
    for step in 1..=10u32 {
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        exec_clock.step_one_wake();
        let snap = rt.block_on(sup.fresh_snapshot(None)).expect("enable snapshot");
        if snap.owner.is_torqued {
            enabled_step = Some(step);
            transitions.push(format!("exec_enabled:step={step}:torqued=true"));
            break;
        }
    }
    assert!(enabled_step.is_some(), "executor TorqueOn must arm the driver");

    // Two energized releases before deliberate executor process-exit disable.
    for hold in 1..=2u32 {
        bus.with(|s| {
            s.set_pose(&[0.0; 7]);
            s.push_all_feedback();
        });
        exec_clock.step_one_wake();
        let snap_h = rt.block_on(sup.fresh_snapshot(None)).expect("hold snapshot");
        transitions.push(format!("exec_hold={hold}:torqued={}", snap_h.owner.is_torqued));
    }

    // Real Executor exit path (`emergency_disable_and_join` -> `LC_REQ_PROCESS_EXIT`).
    let exit_outcome = handle.emergency_disable_and_join();
    transitions.push(format!(
        "exec_exit:outcome={exit_outcome:?}:owner_state={}",
        handle.lifecycle_owner_state()
    ));
    assert_eq!(
        exit_outcome,
        armd::supervisor::PanicDisableOutcome::Confirmed,
        "executor process exit must confirm hardware disable"
    );

    sup.torque_shadow_hub().drain_now();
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
    drop(handle);
    drop(sup);
    drop(rt);
    Pr4aDriverTrace {
        can_frames: frames,
        serial_packets_hex: Vec::new(),
        transitions,
    }
}

fn pr4a_capture_feetech_6axis_enable_and_scheduled_shutdown(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::rt_contract::{ReleaseIo, ReleaseSchedule, RtDriverExt};
    use armd::model::JointState;
    use armd::protocol::feetech as ft_wire;
    use std::sync::atomic::{AtomicBool, AtomicU64};

    struct ParityFt6 {
        clock: Arc<MockClock>,
        tx: Arc<Mutex<Vec<Vec<u8>>>>,
        rx: VecDeque<(Instant, Vec<u8>)>,
        torque_reg: [u8; 6],
    }
    impl ParityFt6 {
        fn deliver(&mut self, b: &mut [u8]) -> usize {
            let Some((at, pkt)) = self.rx.front_mut() else {
                return 0;
            };
            if *at > self.clock.now() {
                return 0;
            }
            let n = b.len().min(pkt.len());
            b[..n].copy_from_slice(&pkt[..n]);
            pkt.drain(..n);
            if pkt.is_empty() {
                self.rx.pop_front();
            }
            n
        }
        fn handle_tx(&mut self, data: &[u8]) {
            self.tx.lock().unwrap().push(data.to_vec());
            if data.len() < 6 || data[0] != 0xFF || data[1] != 0xFF {
                return;
            }
            let inst = data[4];
            let reply_at = self.clock.now() + Duration::from_millis(2);
            let mut combined = Vec::new();
            let push_reply = |out: &mut Vec<u8>, id: u8, reg: u8, count: usize, torque_reg: &[u8; 6]| {
                let mut params = vec![0u8; count];
                let idx = usize::from(id.saturating_sub(1));
                if reg == ft_wire::REG_TORQUE_ENABLE && idx < 6 && count >= 1 {
                    params[0] = torque_reg[idx];
                } else if reg == ft_wire::REG_PRESENT_POSITION && count >= 2 {
                    params[0..2].copy_from_slice(&2048u16.to_le_bytes());
                    if count >= 8 {
                        params[6] = 74; // 7.4V
                        params[7] = 30; // 30 C
                    }
                }
                let len = (params.len() + 2) as u8;
                let mut pkt = vec![0xFF, 0xFF, id, len, 0x00];
                pkt.extend_from_slice(&params);
                let sum: u8 = pkt[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
                pkt.push(!sum);
                out.extend(pkt);
            };
            if inst == ft_wire::INST_READ && data.len() >= 7 {
                push_reply(&mut combined, data[2], data[5], data[6] as usize, &self.torque_reg);
            } else if inst == ft_wire::INST_SYNC_READ && data.len() >= 8 {
                let reg = data[5];
                let count = data[6] as usize;
                for &sid in &data[7..data.len() - 1] {
                    push_reply(&mut combined, sid, reg, count, &self.torque_reg);
                }
            } else if inst == ft_wire::INST_SYNC_WRITE && data.len() >= 8 {
                let reg = data[5];
                let dlen = data[6] as usize;
                let payload = &data[7..data.len() - 1];
                let stride = 1 + dlen;
                if stride > 1 {
                    for chunk in payload.chunks_exact(stride) {
                        let idx = usize::from(chunk[0].saturating_sub(1));
                        if idx < 6 {
                            if reg == ft_wire::REG_GOAL_POSITION {
                                self.torque_reg[idx] = 1;
                            } else if reg == ft_wire::REG_TORQUE_ENABLE && dlen >= 1 {
                                self.torque_reg[idx] = chunk[1];
                            }
                        }
                    }
                }
            } else if inst == ft_wire::INST_WRITE && data.len() >= 8 {
                let idx = usize::from(data[2].saturating_sub(1));
                let reg = data[5];
                if idx < 6 {
                    if reg == ft_wire::REG_GOAL_POSITION {
                        self.torque_reg[idx] = 1;
                    } else if reg == ft_wire::REG_TORQUE_ENABLE {
                        self.torque_reg[idx] = data[6];
                    }
                }
            }
            if !combined.is_empty() {
                self.rx.push_back((reply_at, combined));
            }
        }
    }
    impl Transport for ParityFt6 {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> {
            self.handle_tx(d);
            Ok(d.len())
        }
        fn write_all(&mut self, d: &[u8]) -> Result<(), TransportError> {
            self.handle_tx(d);
            Ok(())
        }
        fn read(&mut self, b: &mut [u8]) -> Result<usize, TransportError> {
            let n = self.deliver(b);
            if n == 0 {
                return Err(TransportError::WouldBlock);
            }
            Ok(n)
        }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> {
            Some(self.clock.clone() as Arc<dyn DriverClock>)
        }
        fn supports_bounded_io(&self) -> bool { true }
        fn tx_wire_budget(&self, _: usize) -> Duration { Duration::from_micros(800) }
        fn write_bounded(&mut self, d: &[u8], _: Instant) -> Result<(), armd::transport::BoundedIoError> {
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
        fn read_bounded(&mut self, b: &mut [u8], dl: Instant) -> Result<usize, armd::transport::BoundedIoError> {
            let at = self.rx.front().map_or(dl, |(at, _)| (*at).min(dl));
            self.clock.advance(at.saturating_duration_since(self.clock.now()));
            Ok(self.deliver(b))
        }
        fn read_bounded_fenced(
            &mut self,
            b: &mut [u8],
            dl: Instant,
            check: &mut dyn FnMut() -> bool,
        ) -> Result<usize, armd::transport::BoundedIoError> {
            let at = self.rx.front().map_or(dl, |(at, _)| (*at).min(dl));
            self.clock.advance(at.saturating_duration_since(self.clock.now()));
            if !check() {
                return Err(armd::transport::BoundedIoError::Fenced);
            }
            Ok(self.deliver(b))
        }
        fn try_read_nonblocking(&mut self, b: &mut [u8]) -> Result<usize, armd::transport::BoundedIoError> {
            Ok(self.deliver(b))
        }
        fn clear_input_nonblocking(&mut self) -> Result<(), armd::transport::BoundedIoError> {
            self.rx.clear();
            Ok(())
        }
        fn tx_outq_bytes(&self) -> Option<usize> { Some(0) }
    }

    let clock = Arc::new(MockClock::new());
    let tx = Arc::new(Mutex::new(Vec::new()));
    let estop_state = Arc::new(armd::rt_core::urgent::EstopState::new());
    let mut drv = FeetechArmDriver::new(
        ParityFt6 {
            clock: clock.clone(),
            tx: tx.clone(),
            rx: VecDeque::new(),
            torque_reg: [0; 6],
        },
        vec![1, 2, 3, 4, 5, 6],
    )
    .with_tx_echo(Some(false))
    .with_calibrated(true);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    drv.set_estop_state(estop_state.clone());
    drv.set_abort_flag(Arc::new(AtomicBool::new(false)));
    // NO preset stopped disable gate; configure 6-axis scheduled rest envelope for Feetech.
    let cfg = build_feetech_6dof_config(shadow);
    let mut env = armd::driver::RestPoseEnvelope::from_config(&cfg);
    env.has_resting_pose = true;
    env.policy_valid = true;
    env.arm_joints[..6].copy_from_slice(&[0, 1, 2, 3, 4, 5]);
    env.arm_joints_len = 6;
    env.rest_positions.fill(0.0);
    env.position_tolerances.fill(0.05);
    env.max_velocities.fill(0.2);
    env.max_total_deviation = 0.2;
    env.has_support_torque_limits = false;
    env.has_support_load_limits = false;
    drv.set_rest_envelope(env);
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(shadow);

    let (mut rt, _hub) =
        ShadowRuntime::new_with_hub(&cfg, shadow, VendorKind::Feetech, true, Some(clock.clone()));
    let mut states = vec![JointState::default(); 6];
    let mut scratch = Vec::with_capacity(6);
    let mut transitions = Vec::new();
    let mut seq = 0u64;

    // 1. Cold-boot feedback reads so feedback is valid before production enable.
    for _ in 0..2 {
        seq += 1;
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(12);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 8,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let _ = drv.read_cached_joint_states_into(&mut states);
        rt.tap_driver_read_post_call(&mut drv, &states, 6);
        let _ = drv.end_release();
    }

    // 2. Real 6-axis Feetech enable (`begin_torque_budgeted(true)` -> Preseed -> Verify -> Confirmed).
    seq += 1;
    clock.advance(Duration::from_millis(20));
    let en_anchor = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: en_anchor + Duration::from_millis(12),
        rx_remaining: 64,
        tx_remaining: 8,
    });
    let en_res = drv.begin_torque_budgeted(true, 64);
    let _ = drv.service_post_output();
    rt.tap_driver_post_output_post_call(&drv, &mut scratch, 6, TorqueIntent::On, false, false);
    let _ = drv.end_release();
    transitions.push(format!(
        "ft6_en_start:res={}:en_state={:?}",
        pr4a_norm_progress(en_res, en_anchor),
        drv.enable_state()
    ));

    let mut en_confirmed = false;
    for step in 1..=12u32 {
        seq += 1;
        clock.advance(Duration::from_millis(45));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(12);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 8,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 64);
        let _ = drv.service_post_output();
        let poll = drv.poll_torque_budgeted(cutoff, 64);
        let _ = drv.end_release();
        if matches!(poll, Ok(armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed))) {
            en_confirmed = true;
            transitions.push(format!(
                "ft6_en_done:step={step}:en_state={:?}",
                drv.enable_state()
            ));
            break;
        }
    }
    assert!(en_confirmed, "6-axis Feetech enable must reach Done(Confirmed)");

    // 3. Latch E-stop, activate Feetech release schedule, and enter scheduled 6-axis shutdown.
    estop_state.request_and_latch();
    seq += 1;
    clock.advance(Duration::from_millis(20));
    let sched_t0 = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: seq,
        tx_cutoff: sched_t0 + Duration::from_millis(18),
        rx_remaining: 64,
        tx_remaining: 8,
    });
    drv.set_release_schedule(Some(ReleaseSchedule {
        index: 0,
        scheduled_at: sched_t0,
        cutoff: sched_t0 + Duration::from_millis(18),
    }));
    let shutdown_deadline = sched_t0 + Duration::from_millis(1500);
    let admitted = drv.begin_scheduled_shutdown(shutdown_deadline, None);
    let _ = drv.end_release();
    transitions.push(format!("ft6_sched_shutdown_admitted={admitted}"));
    assert!(admitted, "6-axis Feetech scheduled shutdown must be admitted");

    let mut shutdown_done = false;
    for sched_idx in 1..=24u64 {
        seq += 1;
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(18);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 64,
            tx_remaining: 8,
        });
        drv.set_release_schedule(Some(ReleaseSchedule {
            index: sched_idx,
            scheduled_at: now,
            cutoff,
        }));
        let res = drv.service_scheduled_shutdown();
        let _ = drv.end_release();
        let done = matches!(
            res,
            Ok(armd::driver::TorqueProgress::Done(armd::driver::TorqueOutcome::Confirmed))
        );
        if done || sched_idx <= 7 {
            transitions.push(format!(
                "ft6_sched_slot={sched_idx}:res={}:dis_mask={:#x}:en_state={:?}",
                pr4a_norm_progress(res, sched_t0),
                drv.disable_dispatched_mask(),
                drv.enable_state()
            ));
        }
        if done {
            shutdown_done = true;
            break;
        }
    }
    assert!(
        shutdown_done,
        "6-axis Feetech scheduled shutdown must complete with Done(Confirmed): {transitions:?}"
    );

    let packets = tx.lock().unwrap().iter().map(|p| pr4a_bytes_hex(p)).collect();
    drop(drv);
    drop(rt);
    Pr4aDriverTrace {
        can_frames: Vec::new(),
        serial_packets_hex: packets,
        transitions,
    }
}

fn pr4a_capture_fashionstar_prod_enable(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::driver::FashionStarArmDriver;
    use armd::protocol::fashionstar as fs_wire;
    use std::sync::atomic::AtomicU64;

    struct ParityFsEn {
        clock: Arc<MockClock>,
        tx: Arc<Mutex<Vec<Vec<u8>>>>,
        input: Vec<u8>,
    }
    impl ParityFsEn {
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
    impl Transport for ParityFsEn {
        fn write(&mut self, d: &[u8]) -> Result<usize, TransportError> { Ok(d.len()) }
        fn write_all(&mut self, _: &[u8]) -> Result<(), TransportError> { Ok(()) }
        fn read(&mut self, _: &mut [u8]) -> Result<usize, TransportError> { Err(TransportError::WouldBlock) }
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
    }

    let clock = Arc::new(MockClock::new());
    let tx = Arc::new(Mutex::new(Vec::new()));
    let mut drv = FashionStarArmDriver::new(
        ParityFsEn {
            clock: clock.clone(),
            tx: tx.clone(),
            input: Vec::new(),
        },
        vec![1, 2],
    )
    .with_bounded_serial_io(ParityFsEn::read_once, ParityFsEn::submit, ParityFsEn::recover);
    drv.set_estop_gate(armd::rt_core::urgent::EstopGate::new(
        Arc::new(AtomicU64::new(0)),
        Arc::new(AtomicU64::new(0)),
    ));
    // NO preset stopped gate; real RT enable sequence.
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(shadow);

    let mut states = Vec::with_capacity(2);
    let mut transitions = Vec::new();
    for seq in 1..=2u64 {
        clock.advance(Duration::from_millis(20));
        let now = clock.now();
        let cutoff = now + Duration::from_millis(12);
        drv.begin_release(ReleaseIo {
            release_seq: seq,
            tx_cutoff: cutoff,
            rx_remaining: 16,
            tx_remaining: 8,
        });
        let _ = drv.read_joint_states_budgeted(&mut states, cutoff, 16);
        let _ = drv.service_post_output();
        let _ = drv.end_release();
    }

    clock.advance(Duration::from_millis(20));
    let anchor = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 3,
        tx_cutoff: anchor + Duration::from_millis(12),
        rx_remaining: 16,
        tx_remaining: 16,
    });
    let res = drv.begin_torque_budgeted(true, 16);
    let _ = drv.end_release();
    transitions.push(format!(
        "fs_en:res={}:en_state={:?}",
        pr4a_norm_progress(res, anchor),
        drv.enable_state()
    ));

    let packets = tx.lock().unwrap().iter().map(|p| pr4a_bytes_hex(p)).collect();
    drop(drv);
    Pr4aDriverTrace {
        can_frames: Vec::new(),
        serial_packets_hex: packets,
        transitions,
    }
}

fn pr4a_capture_robstride_prod_enable(shadow: bool) -> Pr4aDriverTrace {
    use armd::driver::rt_contract::{ReleaseIo, RtDriverExt};
    use armd::protocol::robstride as rs_wire;
    use std::sync::atomic::AtomicU64;

    struct ParityRsEnCan {
        clock: Arc<MockClock>,
        tx: Arc<Mutex<Vec<CanFrame>>>,
        rx: VecDeque<(CanFrame, Instant)>,
    }
    impl CanTransport for ParityRsEnCan {
        fn transmit(&mut self, f: &CanFrame) -> Result<(), TransportError> {
            self.tx.lock().unwrap().push(*f);
            if f.is_extended {
                let comm_type = (f.id >> 24) & 0x1F;
                let motor_id = (f.id & 0xFF) as u8;
                if comm_type == 3 {
                    let fb = CanFrame::new_extended(
                        rs_wire::build_feedback_extended_id(2, motor_id, 0xFD),
                        &[0x80, 0, 0x80, 0, 0x80, 0, 0, 250],
                    )
                    .unwrap();
                    self.rx.push_back((fb, self.clock.now()));
                }
            }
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
        fn flush(&mut self) -> Result<(), TransportError> { Ok(()) }
        fn clock(&self) -> Option<Arc<dyn DriverClock>> { Some(self.clock.clone() as Arc<dyn DriverClock>) }
        fn supports_nonblocking_rt(&self) -> bool { true }
        fn supports_bounded_flush(&self) -> bool { true }
        fn flush_is_noop(&self) -> bool { true }
    }

    let clock = Arc::new(MockClock::new());
    let tx = Arc::new(Mutex::new(Vec::new()));
    let mut drv = RobStrideArmDriver::new(
        ParityRsEnCan {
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
    // NO preset stopped gate; real RT enable sequence.
    drv.set_rt_mode(true);
    drv.set_shadow_enabled(shadow);

    let mut transitions = Vec::new();
    clock.advance(Duration::from_millis(20));
    let anchor = clock.now();
    drv.begin_release(ReleaseIo {
        release_seq: 1,
        tx_cutoff: anchor + Duration::from_millis(12),
        rx_remaining: 32,
        tx_remaining: 16,
    });
    let mut res = drv.begin_torque_budgeted(true, 16);
    if matches!(res, Ok(armd::driver::TorqueProgress::Pending { .. })) {
        res = drv.poll_torque_budgeted(anchor + Duration::from_millis(12), 16);
    }
    let _ = drv.end_release();
    transitions.push(format!(
        "rs_en:res={}:en_state={:?}",
        pr4a_norm_progress(res, anchor),
        drv.enable_state()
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
    Pr4aDriverTrace {
        can_frames: frames,
        serial_packets_hex: Vec::new(),
        transitions,
    }
}

fn pr4a_capture_four_driver_fixture(header: Pr4aParityFixtureHeader) -> Pr4aFourDriverParityFixture {
    Pr4aFourDriverParityFixture {
        header,
        damiao_shadow_off: pr4a_capture_damiao(false),
        damiao_shadow_on: pr4a_capture_damiao(true),
        feetech_shadow_off: pr4a_capture_feetech(false),
        feetech_shadow_on: pr4a_capture_feetech(true),
        fashionstar_shadow_off: pr4a_capture_fashionstar(false),
        fashionstar_shadow_on: pr4a_capture_fashionstar(true),
        robstride_shadow_off: pr4a_capture_robstride(false),
        robstride_shadow_on: pr4a_capture_robstride(true),
        damiao_prod_enable_shadow_off: pr4a_capture_damiao_prod_enable(false),
        damiao_prod_enable_shadow_on: pr4a_capture_damiao_prod_enable(true),
        executor_exit_shadow_off: pr4a_capture_executor_exit(false),
        executor_exit_shadow_on: pr4a_capture_executor_exit(true),
        feetech_6axis_enable_and_scheduled_shutdown_shadow_off:
            pr4a_capture_feetech_6axis_enable_and_scheduled_shutdown(false),
        feetech_6axis_enable_and_scheduled_shutdown_shadow_on:
            pr4a_capture_feetech_6axis_enable_and_scheduled_shutdown(true),
        fashionstar_prod_enable_shadow_off: pr4a_capture_fashionstar_prod_enable(false),
        fashionstar_prod_enable_shadow_on: pr4a_capture_fashionstar_prod_enable(true),
        robstride_prod_enable_shadow_off: pr4a_capture_robstride_prod_enable(false),
        robstride_prod_enable_shadow_on: pr4a_capture_robstride_prod_enable(true),
    }
}

#[test]
fn pr4a_four_driver_wire_and_state_parity_matches_v166_fixture() {
    let raw = include_str!("../fixtures/torque_pr4a_v166_wire_parity.json");
    let expected: Pr4aFourDriverParityFixture =
        serde_json::from_str(raw).expect("parse v1.6.6 parity fixture with header");
    assert_eq!(expected.header.tag, "v1.6.6", "fixture header tag must be v1.6.6");
    assert_eq!(expected.header.tag_commit, "9eceb2df01a6b82a1d43c3e0d3d2bfe3f5a25867", "fixture header tag_commit mismatch");
    assert_eq!(expected.header.generated_by, "scripts/gen_v166_parity_fixture.sh", "fixture must be generated by scripts/gen_v166_parity_fixture.sh");
    let actual = pr4a_capture_four_driver_fixture(expected.header.clone());
    assert_eq!(actual.damiao_shadow_on, actual.damiao_shadow_off, "Damiao shadow on vs off diverged");
    assert_eq!(actual.feetech_shadow_on, actual.feetech_shadow_off, "Feetech shadow on vs off diverged");
    assert_eq!(actual.fashionstar_shadow_on, actual.fashionstar_shadow_off, "FashionStar shadow on vs off diverged");
    assert_eq!(actual.robstride_shadow_on, actual.robstride_shadow_off, "RobStride shadow on vs off diverged");
    assert_eq!(actual.damiao_prod_enable_shadow_on, actual.damiao_prod_enable_shadow_off, "Damiao prod enable shadow on vs off diverged");
    assert_eq!(actual.executor_exit_shadow_on, actual.executor_exit_shadow_off, "Executor exit shadow on vs off diverged");
    assert_eq!(actual.feetech_6axis_enable_and_scheduled_shutdown_shadow_on, actual.feetech_6axis_enable_and_scheduled_shutdown_shadow_off, "Feetech 6-axis scheduled shutdown shadow on vs off diverged");
    assert_eq!(actual.fashionstar_prod_enable_shadow_on, actual.fashionstar_prod_enable_shadow_off, "FashionStar prod enable shadow on vs off diverged");
    assert_eq!(actual.robstride_prod_enable_shadow_on, actual.robstride_prod_enable_shadow_off, "RobStride prod enable shadow on vs off diverged");
    assert!(!actual.damiao_shadow_on.can_frames.is_empty(), "Damiao fixture must capture wire frames");
    assert!(!actual.feetech_shadow_on.serial_packets_hex.is_empty(), "Feetech fixture must capture wire bytes");
    assert!(!actual.fashionstar_shadow_on.serial_packets_hex.is_empty(), "FashionStar fixture must capture wire bytes");
    assert!(!actual.robstride_shadow_on.can_frames.is_empty(), "RobStride fixture must capture wire frames");
    assert!(!actual.damiao_prod_enable_shadow_on.can_frames.is_empty(), "Damiao prod enable must capture wire frames");
    assert!(!actual.executor_exit_shadow_on.can_frames.is_empty(), "Executor exit must capture wire frames");
    assert!(!actual.feetech_6axis_enable_and_scheduled_shutdown_shadow_on.serial_packets_hex.is_empty(), "Feetech 6-axis scheduled shutdown must capture wire bytes");
    assert!(!actual.fashionstar_prod_enable_shadow_on.serial_packets_hex.is_empty(), "FashionStar prod enable must capture wire bytes");
    assert!(!actual.robstride_prod_enable_shadow_on.can_frames.is_empty(), "RobStride prod enable must capture wire frames");
    assert_eq!(actual.damiao_shadow_off, expected.damiao_shadow_off, "Damiao (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.damiao_shadow_on, expected.damiao_shadow_on, "Damiao (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.feetech_shadow_off, expected.feetech_shadow_off, "Feetech (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.feetech_shadow_on, expected.feetech_shadow_on, "Feetech (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.fashionstar_shadow_off, expected.fashionstar_shadow_off, "FashionStar (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.fashionstar_shadow_on, expected.fashionstar_shadow_on, "FashionStar (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.robstride_shadow_off, expected.robstride_shadow_off, "RobStride (shadow off) wire/state drifted from v1.6.6");
    assert_eq!(actual.robstride_shadow_on, expected.robstride_shadow_on, "RobStride (shadow on) wire/state drifted from v1.6.6");
    assert_eq!(actual.damiao_prod_enable_shadow_off, expected.damiao_prod_enable_shadow_off, "Damiao prod enable (shadow off) drifted from v1.6.6");
    assert_eq!(actual.damiao_prod_enable_shadow_on, expected.damiao_prod_enable_shadow_on, "Damiao prod enable (shadow on) drifted from v1.6.6");
    assert_eq!(actual.executor_exit_shadow_off, expected.executor_exit_shadow_off, "Executor exit (shadow off) drifted from v1.6.6");
    assert_eq!(actual.executor_exit_shadow_on, expected.executor_exit_shadow_on, "Executor exit (shadow on) drifted from v1.6.6");
    assert_eq!(actual.feetech_6axis_enable_and_scheduled_shutdown_shadow_off, expected.feetech_6axis_enable_and_scheduled_shutdown_shadow_off, "Feetech 6-axis scheduled shutdown (shadow off) drifted from v1.6.6");
    assert_eq!(actual.feetech_6axis_enable_and_scheduled_shutdown_shadow_on, expected.feetech_6axis_enable_and_scheduled_shutdown_shadow_on, "Feetech 6-axis scheduled shutdown (shadow on) drifted from v1.6.6");
    assert_eq!(actual.fashionstar_prod_enable_shadow_off, expected.fashionstar_prod_enable_shadow_off, "FashionStar prod enable (shadow off) drifted from v1.6.6");
    assert_eq!(actual.fashionstar_prod_enable_shadow_on, expected.fashionstar_prod_enable_shadow_on, "FashionStar prod enable (shadow on) drifted from v1.6.6");
    assert_eq!(actual.robstride_prod_enable_shadow_off, expected.robstride_prod_enable_shadow_off, "RobStride prod enable (shadow off) drifted from v1.6.6");
    assert_eq!(actual.robstride_prod_enable_shadow_on, expected.robstride_prod_enable_shadow_on, "RobStride prod enable (shadow on) drifted from v1.6.6");
}

#[cfg(feature = "rt-probe")]
#[test]
fn pr4a_four_driver_wire_and_state_parity_matches_v166_fixture_with_rt_probe_on() {
    armd::rt_core::probe::enable();
    armd::rt_core::probe::reset_for_test();
    pr4a_four_driver_wire_and_state_parity_matches_v166_fixture();
    armd::rt_core::probe::disable();
}
