use super::*;
use armd::driver::{ArmDriverError, EnableState, TorqueProgress};
use armd::transport::{CanFrame, CanTransport, DriverClock, MockClock, TransportError};

const RANGE_REGISTERS: [u8; 4] =
    [damiao::RID_CTRL_MODE, damiao::RID_PMAX, damiao::RID_VMAX, damiao::RID_TMAX];

fn range_reads(joints: impl IntoIterator<Item = u16>) -> Vec<(u16, u8)> {
    joints.into_iter().flat_map(|joint| RANGE_REGISTERS.map(|rid| (joint, rid))).collect()
}

fn timeout_reads() -> impl Iterator<Item = (u16, u8)> {
    (1..=7).map(|joint| (joint, damiao::RID_TIMEOUT))
}

fn register_reads(frames: &[CanFrame]) -> Vec<(u16, u8)> {
    frames
        .iter()
        .filter(|frame| frame.id == 0x7ff && frame.data[2] == damiao::REG_READ)
        .map(|frame| (u16::from_le_bytes([frame.data[0], frame.data[1]]), frame.data[3]))
        .collect()
}

fn is_read_only(frame: &CanFrame) -> bool {
    frame.id == 0x7ff && matches!(frame.data[2], damiao::REG_READ | 0xcc)
}

async fn ws_enable(ws: &mut WsStream<DuplexStream>, id: u64, generation: u64, epoch: u64) -> Value {
    let body = json!({"enable": true});
    ws_cmd(ws, id, generation, epoch, "/api/v1/torque", body).await
}

async fn wait_for_read(bus: &FakeBus, joint: u16, rid: u8) {
    let wanted = damiao::build_read_register_frame(joint, rid);
    tokio::time::timeout(Duration::from_secs(2), async {
        while !bus.with(|state| state.tx_log.contains(&wanted)) {
            tokio::time::sleep(ms(1)).await;
        }
    })
    .await
    .expect("expected read did not begin");
}

fn set_arm_timeouts(bus: &mut mit_support::FakeBusState) {
    for motor in bus.motors.iter_mut().take(6) {
        motor.set_reg_u32(damiao::RID_TIMEOUT, 2000);
    }
}

async fn shutdown(rig: ExecRig, mut ws: WsStream<DuplexStream>) {
    let _ = ws.close(None).await;
    rig.shutdown().await;
}

fn push_register_reply(bus: &mut mit_support::FakeBusState, index: usize, rid: u8, value: u32) {
    let motor = &bus.motors[index];
    let [lo, hi] = motor.id.to_le_bytes();
    let [a, b, c, d] = value.to_le_bytes();
    let frame =
        CanFrame::new_standard(motor.reply_id, &[lo, hi, damiao::REG_READ, rid, a, b, c, d])
            .unwrap();
    bus.push_rx_at(frame, Some(bus.now().unwrap_or_else(Instant::now)));
}

#[test]
fn msr_executor_reprobe_closes_timeout_window_after_last_flush() {
    let limits = b601_limits(&b601_config(5_000))[..2].to_vec();
    let clock = MockClock::new();
    let bus = FakeBus::with_clock(&limits, clock.clone());
    let mut driver = DamiaoArmDriver::new(bus.clone(), vec![1, 2], vec![Some(2000); 2])
        .unwrap()
        .with_joint_limits(limits)
        .unwrap();
    bus.with(|bus| {
        set_arm_timeouts(bus);
        bus.push_all_feedback();
    });
    assert_eq!(driver.check_mapping_ranges().status, RangeCheckStatus::Passed);
    driver.read_joint_states().unwrap();
    assert!(driver.is_hardware_disarmed_confirmed());
    clock.advance(ms(51));
    bus.clear_log();
    driver.begin_torque_budgeted(true, 0).unwrap();
    let mut poll = || driver.poll_torque_budgeted(clock.now() + ms(10), 64);
    bus.with(|bus| bus.fail_tx_once_after = Some(1));
    let rid = damiao::RID_TIMEOUT;
    for _ in 0..2 {
        poll().unwrap();
        if register_reads(&bus.tx_log()).len() == 2 {
            break;
        }
    }
    assert_refusal_frames(&bus, &[(1, rid), (2, rid)]);
    clock.advance(ms(30));
    poll().unwrap();
    assert_refusal_frames(&bus, &[(1, rid), (2, rid), (2, rid)]);
    clock.advance(ms(25));
    // The conflict arrives after the original 50 ms cutoff, 25 ms after the
    // final successful submission. Both values must be included in the batch.
    bus.with(|bus| push_register_reply(bus, 0, damiao::RID_TIMEOUT, 0));
    assert!(matches!(poll().unwrap(), TorqueProgress::Pending { .. }));
    clock.advance(ms(26));
    let terminal = poll();
    assert!(
        matches!(
            &terminal,
            Err(ArmDriverError::EnableRegisterPreflight("conflicting TIMEOUT readback"))
        ),
        "{terminal:?}"
    );
    assert_refusal_frames(&bus, &[(1, rid), (2, rid), (2, rid)]);
}

#[derive(Default)]
struct BufferedReads {
    queued: Vec<CanFrame>,
    fail_once: bool,
    stale_pmax: bool,
    expire_on_read: Option<u8>,
    batches: Vec<Vec<CanFrame>>,
}

struct BufferedReadBus {
    wire: FakeBus,
    clock: MockClock,
    state: Arc<std::sync::Mutex<BufferedReads>>,
}

impl CanTransport for BufferedReadBus {
    fn clock(&self) -> Option<Arc<dyn DriverClock>> {
        self.wire.clock()
    }

    fn supports_nonblocking_rt(&self) -> bool {
        true
    }

    fn supports_bounded_flush(&self) -> bool {
        true
    }

    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        if frame.id == 0x7ff && frame.data[2] == damiao::REG_READ {
            let mut state = self.state.lock().unwrap();
            state.queued.push(*frame);
            if state.expire_on_read == Some(frame.data[3]) {
                self.clock.advance(ms(5));
            }
            Ok(())
        } else {
            self.wire.transmit(frame)
        }
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.wire.receive()
    }

    fn receive_timestamped(&mut self) -> Result<(CanFrame, Option<Instant>), TransportError> {
        self.wire.receive_timestamped()
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        let mut state = self.state.lock().unwrap();
        if std::mem::take(&mut state.fail_once) {
            return Err(TransportError::Timeout);
        }
        let frames = std::mem::take(&mut state.queued);
        for frame in &frames {
            self.wire.transmit(frame)?;
            if frame.data[3] == damiao::RID_PMAX && std::mem::take(&mut state.stale_pmax) {
                self.wire.with(|bus| {
                    let motor = &bus.motors[0];
                    let [lo, hi] = motor.id.to_le_bytes();
                    let [a, b, c, d] = motor.limits.p_max.to_le_bytes();
                    let reply = CanFrame::new_standard(
                        motor.reply_id,
                        &[lo, hi, damiao::REG_READ, damiao::RID_PMAX, a, b, c, d],
                    ).unwrap();
                    bus.delayed.push((self.clock.now() + ms(30), reply));
                });
            }
        }
        if !frames.is_empty() {
            state.batches.push(frames);
        }
        Ok(())
    }
}

struct BufferedReadRig {
    driver: DamiaoArmDriver<BufferedReadBus>,
    bus: FakeBus,
    clock: MockClock,
    state: Arc<std::sync::Mutex<BufferedReads>>,
}

impl BufferedReadRig {
    fn new(missing_range: bool) -> Self {
        let limits = b601_limits(&b601_config(5_000))[..1].to_vec();
        let clock = MockClock::new();
        let bus = FakeBus::with_clock(&limits, clock.clone());
        let state = Arc::new(std::sync::Mutex::new(BufferedReads::default()));
        let transport = BufferedReadBus { wire: bus.clone(), clock: clock.clone(), state: state.clone() };
        let mut driver = DamiaoArmDriver::new(transport, vec![1], vec![Some(2000)])
            .unwrap()
            .with_joint_limits(limits)
            .unwrap();
        bus.with(|bus| {
            bus.immediate_replies = true;
            set_arm_timeouts(bus);
            if missing_range {
                bus.motors[0].regs.remove(&damiao::RID_PMAX);
            }
            bus.push_all_feedback();
        });
        let expected = if missing_range { RangeCheckStatus::Unverified } else { RangeCheckStatus::Passed };
        assert_eq!(driver.check_mapping_ranges().status, expected);
        bus.with(|bus| bus.push_all_feedback());
        driver.read_joint_states().unwrap();
        assert!(driver.is_hardware_disarmed_confirmed());
        clock.advance(ms(51));
        bus.clear_log();
        state.lock().unwrap().batches.clear();
        Self { driver, bus, clock, state }
    }

    fn begin(&mut self) -> TorqueProgress {
        self.bus.with(|bus| bus.push_all_feedback());
        self.driver.read_joint_states().unwrap();
        self.driver.begin_torque_budgeted(true, 0).unwrap()
    }

    fn advance_to_wake(&self, progress: TorqueProgress) {
        let TorqueProgress::Pending { wake } = progress else { panic!("{progress:?}") };
        self.clock.advance(wake.saturating_duration_since(self.clock.now()));
    }

    fn poll(&mut self) -> Result<TorqueProgress, ArmDriverError> {
        self.driver.poll_torque_budgeted(self.clock.now() + ms(10), 64)
    }
}

#[test]
fn msr_enable_reprobe_retires_retained_pmax_before_retry() {
    let mut rig = BufferedReadRig::new(true);
    let first = rig.begin();
    rig.advance_to_wake(first);
    rig.state.lock().unwrap().fail_once = true;
    assert!(matches!(
        rig.poll(),
        Err(ArmDriverError::EnableRegisterPreflight("mapping range read flush failed"))
    ));
    assert_eq!(register_reads(&rig.state.lock().unwrap().queued), range_reads([1]));
    assert_refusal_frames(&rig.bus, &[]);

    // The motor supplies a matching PMAX only for the retained request. The
    // current attempt's PMAX receives no reply, even though its other reads do.
    rig.state.lock().unwrap().stale_pmax = true;
    let retry = rig.begin();
    rig.advance_to_wake(retry);
    let quiet = rig.poll().unwrap();
    assert_refusal_frames(&rig.bus, &range_reads([1]));
    assert!(!rig.state.lock().unwrap().stale_pmax);
    rig.clock.advance(ms(20));
    let early = rig.poll().unwrap();
    assert_refusal_frames(&rig.bus, &range_reads([1]));
    assert!(matches!((quiet, early), (TorqueProgress::Pending { wake: a }, TorqueProgress::Pending { wake: b }) if a == b));
    rig.advance_to_wake(early);
    let submitted = rig.poll().unwrap();
    rig.advance_to_wake(submitted);
    let waiting = rig.poll().unwrap();
    rig.advance_to_wake(waiting);
    let terminal = rig.poll();
    assert!(matches!(terminal, Err(ArmDriverError::MotorNoReply { joint_mask: 1 })), "{terminal:?}");
    let state = rig.state.lock().unwrap();
    let batches: Vec<_> = state.batches.iter().map(|frames| register_reads(frames)).collect();
    assert_eq!(batches, [range_reads([1]), range_reads([1])]);
    assert_refusal_frames(&rig.bus, &range_reads([1, 1]));
    assert!(rig.driver.is_hardware_disarmed_confirmed());
}

#[test]
fn msr_enable_reprobe_refuses_range_and_timeout_flush_after_cutoff() {
    for (missing_range, rid, reason) in [
        (true, damiao::RID_CTRL_MODE, "mapping range read flush cutoff exceeded"),
        (false, damiao::RID_TIMEOUT, "register read flush cutoff exceeded"),
    ] {
        let mut rig = BufferedReadRig::new(missing_range);
        let mut progress = rig.begin();
        rig.state.lock().unwrap().expire_on_read = Some(rid);
        let mut refused = false;
        for release in 1..=8 {
            rig.advance_to_wake(progress);
            rig.driver.begin_control_release(release);
            rig.driver.set_tx_release_deadline(Some(rig.clock.now() + ms(5)));
            let result = rig.poll();
            rig.driver.set_tx_release_deadline(None);
            match result {
                Ok(pending @ TorqueProgress::Pending { .. }) => progress = pending,
                Err(ArmDriverError::EnableRegisterPreflight(actual)) => {
                    assert_eq!(actual, reason);
                    refused = true;
                    break;
                }
                other => panic!("unexpected terminal for register {rid}: {other:?}"),
            }
        }
        assert!(refused, "register {rid} did not reach cutoff");
        let state = rig.state.lock().unwrap();
        assert_eq!(register_reads(&state.queued), [(1, rid)]);
        assert!(state.batches.is_empty());
        assert_refusal_frames(&rig.bus, &[]);
        assert!(rig.driver.is_hardware_disarmed_confirmed());
    }
}

fn assert_refusal_frames(bus: &FakeBus, expected_reads: &[(u16, u8)]) {
    let frames = bus.tx_log();
    assert_eq!(register_reads(&frames), expected_reads);
    assert!(frames.iter().all(is_read_only), "refusal emitted a drive or write frame: {frames:?}");
}

fn assert_enable_frames(bus: &FakeBus, expected_preflight: &[(u16, u8)]) {
    let frames = bus.tx_log();
    let first_drive_or_write = frames
        .iter()
        .position(|frame| !is_read_only(frame))
        .expect("successful enable must transmit a drive frame");
    let reads = register_reads(&frames[..first_drive_or_write]);
    assert!(reads.starts_with(expected_preflight), "pre-drive register reads: {reads:?}");
    assert!(
        reads[expected_preflight.len()..].iter().all(|&(_, rid)| rid == damiao::RID_CTRL_MODE),
        "unexpected reads after TIMEOUT preflight: {reads:?}"
    );
    assert_eq!(
        register_reads(&frames).iter().filter(|&&(_, rid)| rid == damiao::RID_TIMEOUT).count(),
        7,
        "each axis needs one fresh TIMEOUT read per Enable"
    );
    assert!(enable_tx_count(bus) >= 7);
}

async fn start_after_silent_probe(
    setup: impl FnOnce(&mut mit_support::FakeBusState),
) -> (ExecRig, WsStream<DuplexStream>, u64, u64) {
    let (client, server) = tokio::io::duplex(16 * 1024);
    let rig = ExecRig::start_with_listener(
        b601_config(5_000),
        OperatorAuth::disabled(),
        |bus, _| setup(bus),
        |_| {},
        Some(server),
        true,
    )
    .await;
    let (mut ws, _) = client_async("ws://localhost/api/v1/ws?obs_hz=5", client).await.unwrap();
    let generation = ws_acquire_lease(&mut ws, "late_motor_power").await;
    let obs = rig.sup.observation().await.unwrap();
    assert_eq!(obs.enable_state, EnableState::Disabled);
    let ranges = obs.driver_range_check.as_ref().unwrap();
    assert_eq!(ranges.status, RangeCheckStatus::Unverified);
    assert!(ranges.joints.iter().all(|joint| joint.reported.is_none()));
    rig.bus.clear_log();
    (rig, ws, generation, obs.epoch_id)
}

async fn assert_clean_refusal(rig: &ExecRig, epoch: u64) {
    // Include the later owner releases that would service a FailedHold or latch an
    // unverified hold-mode watchdog.
    tokio::time::sleep(ms(230)).await;
    let obs = rig.sup.observation().await.unwrap();
    assert_eq!(obs.safety_state, SafetyState::Idle);
    assert_eq!(obs.enable_state, EnableState::Disabled);
    assert_eq!(obs.epoch_id, epoch);
    assert!(!obs.is_torqued);
    assert!(obs.fault.is_none() && obs.safe_hold.is_none());
    assert!(obs.watchdog_park_blocked_reason.is_none());
}

async fn check_enable_after_late_power_up(drop_range_replies: bool) {
    let (rig, mut ws, generation, epoch) = start_after_silent_probe(|bus| {
        set_arm_timeouts(bus);
        if drop_range_replies {
            for i in [1, 5] {
                bus.motors[i].regs.remove(&damiao::RID_PMAX);
            }
        }
    })
    .await;
    let (request, mut expected) = if drop_range_replies {
        let rejected = ws_enable(&mut ws, 1, generation, epoch).await;
        assert_motor_no_reply(&rejected);
        assert_clean_refusal(&rig, epoch).await;
        assert_refusal_frames(&rig.bus, &range_reads(1..=7));
        rig.bus.with(|bus| {
            for i in [1, 5] {
                let motor = &mut bus.motors[i];
                motor.set_reg_u32(damiao::RID_PMAX, motor.limits.p_max.to_bits());
            }
        });
        rig.bus.clear_log();
        (2, range_reads([2, 6]))
    } else {
        (1, range_reads(1..=7))
    };
    let enabled = ws_enable(&mut ws, request, generation, epoch).await;
    assert_eq!(enabled["type"], json!("command_ack"), "{enabled}");
    expected.extend(timeout_reads());
    assert_enable_frames(&rig.bus, &expected);
    let obs = rig.sup.observation().await.unwrap();
    assert_eq!(obs.safety_state, SafetyState::Armed);
    assert!(obs.is_torqued && obs.fault.is_none());
    let ranges = obs.driver_range_check.unwrap();
    assert_eq!(ranges.status, RangeCheckStatus::Passed);
    assert!(ranges.joints.iter().all(|joint| joint.status == RangeCheckStatus::Passed));
    shutdown(rig, ws).await;
}

fn assert_motor_no_reply(rejected: &Value) {
    assert_eq!(rejected["type"], json!("command_reject"), "{rejected}");
    assert_eq!(rejected["status"], json!(409), "{rejected}");
    assert_eq!(rejected["code"], json!("MOTOR_NO_REPLY"), "{rejected}");
    assert_eq!(rejected["joints"], json!(["joint_2", "joint_6"]), "{rejected}");
    assert_eq!(rejected["safety_state"], json!("Idle"), "{rejected}");
    assert_eq!(rejected["recoverable"], json!(true), "{rejected}");
    assert_eq!(
        rejected["recovery_action"],
        json!("check_motor_power_and_retry_enable"),
        "{rejected}"
    );
    let message = rejected["message"].as_str().unwrap();
    assert!(message.contains("motor power") && message.contains("Enable"), "{rejected}");
    assert!(!message.contains("unheld"), "{rejected}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_names_silent_joints_then_enables_when_they_reply() {
    check_enable_after_late_power_up(true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_refuses_measured_range_mismatch_before_timeout() {
    let (rig, mut ws, generation, epoch) = start_after_silent_probe(|bus| {
        let motor = &mut bus.motors[1];
        motor.set_reg_u32(damiao::RID_PMAX, (2.0 * motor.limits.p_max).to_bits());
    })
    .await;
    let rejected = ws_enable(&mut ws, 1, generation, epoch).await;
    assert_eq!(rejected["type"], json!("command_reject"), "{rejected}");
    assert_eq!(rejected["code"], json!("MOTOR_RANGE_MISMATCH"), "{rejected}");
    assert_clean_refusal(&rig, epoch).await;
    assert_refusal_frames(&rig.bus, &range_reads(1..=2));
    let obs = rig.sup.observation().await.unwrap();
    let ranges = obs.driver_range_check.unwrap();
    assert_eq!(ranges.status, RangeCheckStatus::Mismatch);
    assert_eq!(ranges.joints[1].status, RangeCheckStatus::Mismatch);
    assert_eq!(ranges.joints[1].reported.unwrap()[0], 2.0 * ranges.joints[1].configured[0]);
    shutdown(rig, ws).await;
}

async fn check_disarm_proof_without_ambient_feedback(solicited_replies: bool) {
    let (rig, mut ws, generation, epoch) = start_after_silent_probe(|bus| {
        // Seven missing reads give the cached feedback time to age past 250 ms.
        for motor in &mut bus.motors {
            motor.regs.remove(&damiao::RID_PMAX);
        }
    })
    .await;
    let pause_feeder = async {
        wait_for_read(&rig.bus, 1, damiao::RID_CTRL_MODE).await;
        rig.feeder_paused.store(true, Ordering::Release);
        if !solicited_replies {
            rig.bus.with(|bus| {
                for motor in &mut bus.motors {
                    motor.mute_feedback = true;
                }
            });
        }
    };
    let (rejected, ()) = tokio::join!(ws_enable(&mut ws, 1, generation, epoch), pause_feeder);
    assert_eq!(rejected["type"], json!("command_reject"), "{rejected}");
    if solicited_replies {
        assert_eq!(rejected["code"], json!("MOTOR_NO_REPLY"), "{rejected}");
        assert_eq!(rejected["safety_state"], json!("Idle"), "{rejected}");
        assert_refusal_frames(&rig.bus, &range_reads(1..=7));
        let frames = rig.bus.tx_log();
        let first_read = damiao::build_read_register_frame(1, damiao::RID_CTRL_MODE);
        let first_range = frames.iter().position(|frame| *frame == first_read).unwrap();
        for id in 1..=7 {
            assert!(frames[first_range..].contains(&damiao::build_refresh_frame(id)));
        }
        assert_clean_refusal(&rig, epoch).await;
    } else {
        assert_eq!(rejected["code"], json!("ENABLE_FAILED"), "{rejected}");
        assert_eq!(enable_tx_count(&rig.bus), 0);
        let obs = rig.sup.observation().await.unwrap();
        assert!(!obs.feedback_valid);
        assert!(obs.fault.is_some());
        rig.bus.with(|bus| {
            for motor in &mut bus.motors {
                motor.mute_feedback = false;
            }
        });
    }
    shutdown(rig, ws).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_cannot_refuse_cleanly_after_disarm_evidence_expires() {
    check_disarm_proof_without_ambient_feedback(false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_keeps_disarm_proof_with_solicited_status_only() {
    check_disarm_proof_without_ambient_feedback(true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_aborts_on_untimestamped_adverse_status() {
    let (rig, mut ws, generation, epoch) = start_after_silent_probe(|bus| {
        set_arm_timeouts(bus);
        bus.motors[0].regs.remove(&damiao::RID_PMAX);
    })
    .await;
    let inject = async {
        wait_for_read(&rig.bus, 1, damiao::RID_PMAX).await;
        rig.bus.with(|bus| {
            let off = bus.motors[0].feedback_frame();
            let mut on = off;
            on.data[0] |= 0x10;
            bus.push_rx_at(on, None);
            // A newer valid Off frame must not erase the adverse evidence
            // for this Enable attempt.
            bus.push_rx_at(off, Some(Instant::now()));
            let pmax = bus.motors[0].limits.p_max.to_bits();
            push_register_reply(bus, 0, damiao::RID_PMAX, pmax);
        });
    };
    let (rejected, ()) = tokio::join!(ws_enable(&mut ws, 1, generation, epoch), inject,);
    assert_eq!(rejected["code"], json!("ENABLE_FAILED"), "{rejected}");
    assert_refusal_frames(&rig.bus, &range_reads([1]));
    assert!(rig.sup.observation().await.unwrap().fault.is_some());
    shutdown(rig, ws).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_checks_timeout_before_mode_write_then_restores_at_rest() {
    let (rig, mut ws, generation, epoch) = start_after_silent_probe(|bus| {
        bus.motors[6].set_reg_u32(damiao::RID_CTRL_MODE, damiao::CTRL_MODE_POS_VEL);
        // The motors do not keep Enable's TIMEOUT restore: Enable refuses after one attempt.
        for motor in &mut bus.motors[..6] {
            motor.ignore_timeout_writes = true;
        }
    })
    .await;
    let rejected = ws_enable(&mut ws, 1, generation, epoch).await;
    assert_timeout_unset_refusal(
        &rejected,
        &["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"],
    );
    assert_clean_refusal(&rig, epoch).await;
    let mut expected = range_reads(1..=7);
    expected.extend(timeout_reads());
    expected.extend(timeout_reads());
    let frames = rig.bus.tx_log();
    assert_eq!(register_reads(&frames), expected);
    let writes: Vec<_> = frames.iter().filter(|frame| !is_read_only(frame)).collect();
    assert!(
        writes.iter().all(|f| f.id == 0x7ff && f.data[2] == damiao::REG_WRITE && f.data[3] == damiao::RID_TIMEOUT),
        "the refusal may only emit Enable's TIMEOUT restore writes: {writes:?}"
    );
    assert_eq!(writes.len(), 6);
    rig.bus.with(|bus| bus.motors.iter_mut().for_each(|m| m.ignore_timeout_writes = false));
    assert_eq!(rig.bus.with(|bus| bus.motors[6].ctrl_mode()), damiao::CTRL_MODE_POS_VEL);
    assert_eq!(
        rig.sup.observation().await.unwrap().driver_range_check.unwrap().status,
        RangeCheckStatus::Passed
    );

    rig.bus.clear_log();
    let restored = ws_cmd(
        &mut ws,
        2,
        generation,
        epoch,
        mit::TIMEOUT_PATH,
        json!({"joints": [1, 2, 3, 4, 5, 6], "timeout_counts": 2000, "dry_run": false}),
    )
    .await;
    assert_eq!(restored["type"], json!("command_ack"), "{restored}");
    assert_eq!(timeout_writes(&rig.bus), (1..=6).map(|joint| (joint, 2000)).collect::<Vec<_>>());
    assert_eq!(enable_tx_count(&rig.bus), 0);
    rig.bus.clear_log();
    let enabled = ws_enable(&mut ws, 3, generation, rig.epoch().await).await;
    assert_eq!(enabled["type"], json!("command_ack"), "{enabled}");
    assert_enable_frames(&rig.bus, &timeout_reads().collect::<Vec<_>>());
    assert_eq!(rig.bus.with(|bus| bus.motors[6].ctrl_mode()), damiao::CTRL_MODE_POS_FORCE);
    assert_eq!(rig.sup.observation().await.unwrap().safety_state, SafetyState::Armed);
    shutdown(rig, ws).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn msr_executor_reprobe_with_matching_registers_enables_on_first_attempt() {
    check_enable_after_late_power_up(false).await;
}
