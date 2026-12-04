use super::*;
use crate::transport::MockClock;

#[test]
fn resolve_shadow_enabled_precedence_and_spellings() {
    assert!(resolve_shadow_enabled(true, None).unwrap());
    assert!(!resolve_shadow_enabled(false, None).unwrap());
    assert!(resolve_shadow_enabled(true, Some("")).unwrap());
    for s in ["1", "true", "TRUE", "on", "On", "yes", " YES "] {
        assert!(resolve_shadow_enabled(false, Some(s)).unwrap(), "{s}");
    }
    for s in ["0", "false", "FALSE", "off", "Off", "no", " NO "] {
        assert!(!resolve_shadow_enabled(true, Some(s)).unwrap(), "{s}");
    }
    assert!(resolve_shadow_enabled(true, Some("maybe")).is_err());
}

#[test]
fn clock_normalization_handles_pre_origin_sub_us_future_and_settle() {
    let mc = Arc::new(MockClock::new());
    let t_pre = mc.now();
    mc.advance(Duration::from_millis(50));
    let mut sc = ShadowClock::new(Some(mc.clone() as Arc<dyn DriverClock>));

    // Valid pre-origin timestamp stays strictly below origin bias (no saturation to 0).
    let pre_us = sc.instant_to_us(t_pre);
    assert_eq!(pre_us, SHADOW_ORIGIN_BIAS_US - 50_000);
    assert!(pre_us < SHADOW_ORIGIN_BIAS_US);

    // Sub-microsecond future RX (1 ns ahead of decode_now) must map strictly > now_us.
    let decode_now = mc.now();
    let future_1ns = decode_now + Duration::from_nanos(1);
    let (rx_us, now_us) = sc.normalize_valid_rx_us(future_1ns, decode_now, None, false);
    assert!(rx_us > now_us, "1ns future must stay > now_us: rx={rx_us} now={now_us}");

    // Sub-microsecond strict > 20ms settle boundary: write_done at +0.2us, rx at +20ms+0.8us
    // floors to exact +20000us unless preserved by live_post_settle.
    let mw = mc.now() + Duration::from_nanos(200);
    let mw_us = sc.instant_to_us(mw);
    let rx_past_20ms = mw + Duration::from_millis(20) + Duration::from_nanos(600);
    let decode_at = rx_past_20ms + Duration::from_nanos(100);
    let (rx_us, now_us) =
        sc.normalize_valid_rx_us(rx_past_20ms, decode_at, Some(mw_us), true);
    assert!(
        rx_us > mw_us + REST_SETTLE_US,
        "strict >20ms ns settle must survive µs conversion: rx={rx_us} mw={mw_us}"
    );
    assert!(rx_us <= now_us);
}

#[test]
fn overflow_cutoffs_credit_pre_loss_backlog_and_latch_terminal_loss() {
    let cfg = ArmConfig::rebot_dm();
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);

    // Push 5 clean releases -> all verifiable and credited.
    for r in 1..=5u64 {
        rt.enqueue(ShadowInputKind::Release {
            release_seq: r,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: false,
        });
    }
    rt.flush_and_drain_sync();
    let snap1 = hub.snapshot();
    assert_eq!(snap1.events_processed, 5);
    assert!(!snap1.ring.interval_unverifiable);
    assert_eq!(snap1.ring.first_unverifiable_seq, None);

    // Enqueue 2 valid items, then trigger a terminal staging drop with no subsequent flush records.
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 6,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: false,
    });
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 7,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: false,
    });
    // Simulate driver staging overflow of 3 dropped obs right after seq 7.
    rt.drain_driver_staging_into_fifo(|_scratch| (0, 3));
    rt.flush_and_drain_sync();

    let snap2 = hub.snapshot();
    assert_eq!(snap2.events_processed, 7);
    assert!(snap2.ring.interval_unverifiable);
    assert_eq!(snap2.ring.first_unverifiable_seq, Some(8));
    assert_eq!(snap2.ring.staging_dropped_records, 3);
    assert_eq!(snap2.ring.staging_overflow_events, 1);

    // Subsequent clean records NEVER clear the latched unverifiable status.
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 8,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: false,
    });
    rt.flush_and_drain_sync();
    let snap3 = hub.snapshot();
    assert!(snap3.ring.interval_unverifiable);
    assert_eq!(snap3.ring.first_unverifiable_seq, Some(8));
}

#[test]
fn ring_saturation_marks_unverifiable_and_writes_blackbox() {
    struct MemSink(Arc<Mutex<Vec<String>>>);
    impl ShadowBlackBoxSink for MemSink {
        fn write_shadow_line(&mut self, line: &[u8]) -> io::Result<()> {
            self.0
                .lock()
                .unwrap()
                .push(String::from_utf8_lossy(line).into_owned());
            Ok(())
        }
    }

    let cfg = ArmConfig::rebot_dm();
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
    let lines = Arc::new(Mutex::new(Vec::new()));
    hub.attach_blackbox_sink(Box::new(MemSink(lines.clone())), 1, Instant::now());

    // Overfill SPSC ring (capacity 1024) without draining!
    for r in 1..=(SHADOW_RING_CAPACITY as u64 + 20) {
        rt.enqueue(ShadowInputKind::Release {
            release_seq: r,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: false,
        });
        rt.flush_deferred_steps();
    }
    // Even before draining, atomic watermark & blackbox compact reflect loss!
    assert!(hub.overflow_atomics().blackbox_compact().is_some_and(|c| c.u && c.drop == 20));
    hub.drain_now();
    hub.stop_and_flush_bounded(Duration::from_secs(1));
    let snap = hub.snapshot();
    assert!(snap.ring.interval_unverifiable);
    assert_eq!(snap.ring.ring_dropped_records, 20);
    assert_eq!(snap.ring.first_unverifiable_seq, Some(SHADOW_RING_CAPACITY as u64 + 1));
    // Flush the decoupled "armd-shadow-bb" writer thread before asserting on the sink.
    hub.stop_and_flush_bounded(Duration::from_secs(2));
    assert!(hub.snapshot().ring.blackbox_written >= 1);
    assert!(
        lines.lock().unwrap().iter().any(|l| l.contains("\"event\":\"overflow\"")),
        "expected overflow blackbox line: {:?}",
        lines.lock().unwrap()
    );
}

#[test]
fn fault_injection_is_counted_classified_and_logged() {
    struct MemSink(Arc<Mutex<Vec<String>>>);
    impl ShadowBlackBoxSink for MemSink {
        fn write_shadow_line(&mut self, line: &[u8]) -> io::Result<()> {
            self.0
                .lock()
                .unwrap()
                .push(String::from_utf8_lossy(line).into_owned());
            Ok(())
        }
    }

    let cfg = ArmConfig::rebot_dm();
    let (mut rt, hub) = ShadowRuntime::new_with_hub(&cfg, true, VendorKind::Damiao, true, None);
    let lines = Arc::new(Mutex::new(Vec::new()));
    hub.attach_blackbox_sink(Box::new(MemSink(lines.clone())), 2, Instant::now());

    rt.set_injected_fault(ShadowFaultInjection::InjectSpuriousDisable {
        recipients: ChannelMask::from_count(7),
    });
    rt.enqueue(ShadowInputKind::Release {
        release_seq: 1,
        live_intent: TorqueIntent::Off,
        live_is_torqued: false,
        live_stopped: false,
    });
    rt.flush_and_drain_sync();
    hub.stop_and_flush_bounded(Duration::from_secs(1));

    let snap = hub.snapshot();
    assert_eq!(snap.taxonomy.extra_action, 1);
    assert_eq!(snap.unexplained_divergences_total, 1);
    assert_eq!(snap.recent_divergences.len(), 1);
    assert_eq!(
        snap.recent_divergences[0].category,
        DivergenceCategory::ExtraAction
    );
    assert!(hub.overflow_atomics().blackbox_compact().is_some_and(|c| c.d == 1));
    // Flush the decoupled "armd-shadow-bb" writer thread before asserting on the sink.
    hub.stop_and_flush_bounded(Duration::from_secs(2));
    assert!(hub.snapshot().ring.blackbox_written >= 1);
    assert!(lines
        .lock()
        .unwrap()
        .iter()
        .any(|l| l.contains("\"event\":\"divergence\"") && l.contains("extra_action")));
}

#[test]
fn grouped_hand_topology_runs_through_shadow_on_both_owners() {
    for owner in [ShadowOwner::Legacy, ShadowOwner::Executor] {
        let tc = TorqueConfig::arm_plus_underactuated_hand();
        let (mut rt, hub) =
            ShadowRuntime::from_torque_config(tc, true, VendorKind::GenericGrouped, None);
        rt.set_owner(owner);
        let op = rt.alloc_live_op_id();
        rt.enqueue(ShadowInputKind::Release {
            release_seq: 1,
            live_intent: TorqueIntent::Off,
            live_is_torqued: false,
            live_stopped: false,
        });
        rt.enqueue(ShadowInputKind::EnableStart {
            live_op_id: op,
            enable_deadline_at: None,
            live_refusal: None,
            live_intent: TorqueIntent::On,
            live_is_torqued: true,
            live_stopped: false,
        });
        rt.flush_and_drain_sync();
        let snap = hub.snapshot();
        assert_eq!(snap.owner, owner);
        assert_eq!(snap.taxonomy.invariant_violation, 0);
        assert_eq!(snap.unexplained_divergences_total, 0);
        assert!(!snap.ring.interval_unverifiable);
    }
}
