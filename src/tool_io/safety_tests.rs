use super::*;
use crate::tool_io::{BoxFuture, EndEffectorIo, EndEffectorIoState};
use std::sync::atomic::{AtomicBool, Ordering};
use tokio::sync::watch;

struct MockEndEffector {
    state_tx: watch::Sender<EndEffectorIoState>,
    keepalive: AtomicBool,
    fail_next_release: AtomicBool,
    calls: Mutex<Vec<String>>,
}

impl MockEndEffector {
    fn new(holding: bool) -> Arc<Self> {
        let mut st = EndEffectorIoState::disconnected("suction");
        st.link = EndEffectorLinkState::Ready;
        if holding {
            st.vacuum = true;
            st.actuating_mask = 0b11;
        }
        let (state_tx, _) = watch::channel(st);
        Arc::new(Self {
            state_tx,
            keepalive: AtomicBool::new(true),
            fail_next_release: AtomicBool::new(false),
            calls: Mutex::new(Vec::new()),
        })
    }

    fn calls(&self) -> Vec<String> {
        self.calls.lock().unwrap().clone()
    }

    fn keepalive(&self) -> bool {
        self.keepalive.load(Ordering::Acquire)
    }
}

impl EndEffectorIo for MockEndEffector {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.state_tx.subscribe()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push(format!("engage:{zone:?}:{hold_ms:?}"));
            let mask = zone_mask(zone);
            self.state_tx.send_modify(|s| {
                s.actuating_mask |= mask;
                s.venting_mask &= !mask;
                s.vacuum = s.actuating_mask != 0;
            });
            Ok(())
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls
                .lock()
                .unwrap()
                .push(format!("release:{zone:?}:{vent_ms:?}"));
            if self.fail_next_release.swap(false, Ordering::AcqRel) {
                return Err(EndEffectorError::Transport("simulated vent failure".into()));
            }
            let mask = zone_mask(zone);
            self.state_tx.send_modify(|s| {
                s.actuating_mask &= !mask;
                s.venting_mask |= mask;
                s.vacuum = s.actuating_mask != 0;
            });
            Ok(())
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            self.calls.lock().unwrap().push("emergency_cut".into());
            self.state_tx.send_modify(|s| {
                s.vacuum = false;
                s.actuating_mask = 0;
                s.venting_mask = 0;
            });
            Ok(())
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async { Ok(()) })
    }

    fn set_keepalive_enabled(&self, enabled: bool) {
        self.keepalive.store(enabled, Ordering::Release);
    }

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async {})
    }
}

#[tokio::test]
async fn estop_while_holding_retains_for_30s_then_releases_without_emergency_cut() {
    let mock = MockEndEffector::new(true);
    let cfg = ToolIoSafetyConfig {
        estop_retention: Duration::from_secs(30),
        park_retention_max: Duration::from_secs(60),
        vent_ms: 10,
    };
    let rt = ToolIoRuntime::new(mock.clone(), cfg);
    let t0 = Instant::now();
    let estop_view = ArmSafetyView {
        e_stop_latched: true,
        lease_active: true,
        is_torqued: true,
        at_rest: true,
        ..Default::default()
    };

    // At t0: enters BoundedRetention, keeps pumping & keepalive ON, does NOT drop payload
    rt.step_interlock(estop_view, t0).await;
    assert!(mock.keepalive());
    assert!(mock.calls().is_empty());
    let obs = rt.observation();
    assert!(obs.retention_active);
    assert!(obs.retention_remaining_s.unwrap() > 25.0);

    // At t0 + 15 s: still retaining
    rt.step_interlock(estop_view, t0 + Duration::from_secs(15))
        .await;
    assert!(mock.keepalive());
    assert!(mock.calls().is_empty());

    // At t0 + 30 s: retention expires -> issues `release` (vent pulse), NEVER followed by emergency_cut
    rt.step_interlock(estop_view, t0 + Duration::from_secs(30))
        .await;
    assert!(!mock.keepalive());
    assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
    assert!(!rt.observation().retention_active);
}

#[tokio::test]
async fn explicit_release_overrides_estop_bounded_retention_immediately() {
    let mock = MockEndEffector::new(true);
    let cfg = ToolIoSafetyConfig {
        estop_retention: Duration::from_secs(30),
        park_retention_max: Duration::from_secs(60),
        vent_ms: 10,
    };
    let rt = ToolIoRuntime::new(mock.clone(), cfg);
    let t0 = Instant::now();
    let estop_view = ArmSafetyView {
        e_stop_latched: true,
        is_torqued: true,
        at_rest: true,
        ..Default::default()
    };

    rt.step_interlock(estop_view, t0).await;
    assert!(rt.observation().retention_active);

    rt.explicit_release(EndEffectorZone::All, Some(800))
        .await
        .unwrap();
    assert!(!mock.keepalive());
    assert_eq!(mock.calls(), vec!["release:All:Some(800)"]);
    assert!(!rt.observation().retention_active);
}

#[tokio::test]
async fn explicit_vent_survives_following_safety_polls() {
    for view in [
        ArmSafetyView {
            e_stop_latched: true,
            ..Default::default()
        },
        ArmSafetyView {
            is_fault: true,
            ..Default::default()
        },
        ArmSafetyView {
            in_safe_hold: true,
            ..Default::default()
        },
    ] {
        let mock = MockEndEffector::new(true);
        let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
        let t0 = Instant::now();
        rt.step_interlock(view, t0).await;
        rt.explicit_release(EndEffectorZone::All, Some(800))
            .await
            .unwrap();
        for ms in [50, 100, 400, 799] {
            rt.step_interlock(view, t0 + Duration::from_millis(ms))
                .await;
        }
        mock.state_tx.send_modify(|s| s.venting_mask = 0);
        rt.step_interlock(view, t0 + Duration::from_millis(850))
            .await;
        assert_eq!(
            mock.calls(),
            vec!["release:All:Some(800)"],
            "vent must not be cut by safety polls"
        );
    }
}

#[tokio::test]
async fn estop_while_idle_issues_immediate_emergency_cut_once() {
    let mock = MockEndEffector::new(false);
    let rt = ToolIoRuntime::new(mock.clone(), ToolIoSafetyConfig::default());
    let t0 = Instant::now();
    let estop_view = ArmSafetyView {
        e_stop_latched: true,
        at_rest: true,
        ..Default::default()
    };

    rt.step_interlock(estop_view, t0).await;
    rt.step_interlock(estop_view, t0 + Duration::from_millis(50))
        .await;
    assert!(!mock.keepalive());
    assert_eq!(mock.calls(), vec!["emergency_cut"]);
}

#[tokio::test]
async fn lease_timeout_retains_during_watchdog_park_then_releases_after_disarm() {
    let mock = MockEndEffector::new(true);
    let cfg = ToolIoSafetyConfig {
        estop_retention: Duration::from_secs(30),
        park_retention_max: Duration::from_secs(60),
        vent_ms: 10,
    };
    let rt = ToolIoRuntime::new(mock.clone(), cfg);
    let t0 = Instant::now();

    // Lease expired, arm still torqued and executing watchdog_park back to rest pose:
    let parking_view = ArmSafetyView {
        is_torqued: true,
        at_rest: true,
        ..Default::default()
    };
    rt.step_interlock(parking_view, t0).await;
    assert!(mock.keepalive());
    assert!(mock.calls().is_empty());
    assert!(rt.observation().retention_active);

    // Arm reaches rest pose and disarms (`is_torqued = false`) -> breaks vacuum via `release`!
    let disarmed_view = ArmSafetyView {
        at_rest: true,
        ..Default::default()
    };
    rt.step_interlock(disarmed_view, t0 + Duration::from_secs(3))
        .await;
    assert!(!mock.keepalive());
    assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
    assert!(!rt.observation().retention_active);
}

#[tokio::test]
async fn unload_disarm_falling_edge_with_active_lease_releases_vacuum_while_disarmed_bench_test_stays_on() {
    let mock = MockEndEffector::new(true);
    let cfg = ToolIoSafetyConfig {
        estop_retention: Duration::from_secs(30),
        park_retention_max: Duration::from_secs(60),
        vent_ms: 10,
    };
    let rt = ToolIoRuntime::new(mock.clone(), cfg);
    let t0 = Instant::now();

    // 1. Bench testing while arm was NEVER torqued (prev_torqued=false, is_torqued=false):
    // suction stays on and keepalive stays active.
    let disarmed_leased = ArmSafetyView {
        lease_active: true,
        at_rest: true,
        ..Default::default()
    };
    rt.step_interlock(disarmed_leased, t0).await;
    assert!(mock.keepalive());
    assert!(mock.calls().is_empty());

    // 2. Arm is torqued while holding workpiece with browser tab open (lease_active=true).
    let torqued_leased = ArmSafetyView {
        lease_active: true,
        is_torqued: true,
        at_rest: true,
        ..Default::default()
    };
    rt.step_interlock(torqued_leased, t0 + Duration::from_millis(50))
        .await;
    assert!(mock.keepalive());
    assert!(mock.calls().is_empty());

    // 3. Operator clicks Unload/Park while keeping browser open -> torque drops (true -> false):
    // interlock automatically breaks vacuum via release!
    rt.step_interlock(disarmed_leased, t0 + Duration::from_secs(2))
        .await;
    assert!(!mock.keepalive());
    assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
}

fn view(lease_active: bool, is_torqued: bool, at_rest: bool) -> ArmSafetyView {
    ArmSafetyView {
        e_stop_latched: false,
        is_fault: false,
        in_safe_hold: false,
        lease_enabled: true,
        lease_active,
        lease_generation: u64::from(lease_active),
        epoch: 0,
        stop_generation: 0,
        active_macro_id: None,
        is_torqued,
        at_rest,
    }
}

fn test_cfg() -> ToolIoSafetyConfig {
    ToolIoSafetyConfig {
        estop_retention: Duration::from_secs(30),
        park_retention_max: Duration::from_secs(60),
        vent_ms: 10,
    }
}

#[tokio::test]
async fn protective_torque_off_away_from_rest_retains_then_vents_after_bounded_window() {
    let mock = MockEndEffector::new(true);
    let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
    let t0 = Instant::now();

    rt.step_interlock(view(true, true, false), t0).await;
    // Protective disable mid-air without a latched Fault: must NOT vent immediately.
    rt.step_interlock(view(true, false, false), t0 + Duration::from_millis(50))
        .await;
    assert!(mock.calls().is_empty());
    assert!(mock.keepalive());
    assert!(rt.observation().retention_active);

    // Lease still active: retention must survive later ticks.
    rt.step_interlock(view(true, false, false), t0 + Duration::from_secs(10))
        .await;
    assert!(mock.calls().is_empty());
    assert!(rt.observation().retention_active);

    rt.step_interlock(view(true, false, false), t0 + Duration::from_secs(31))
        .await;
    assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
    assert!(!rt.observation().retention_active);
}

#[tokio::test]
async fn disarmed_off_rest_hold_vents_once_arm_reaches_rest() {
    let mock = MockEndEffector::new(true);
    let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
    let t0 = Instant::now();
    rt.step_interlock(view(true, true, false), t0).await;
    rt.step_interlock(view(true, false, false), t0 + Duration::from_millis(50))
        .await;
    assert!(mock.calls().is_empty());
    rt.step_interlock(view(true, false, true), t0 + Duration::from_secs(2))
        .await;
    assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
}

#[tokio::test]
async fn lease_free_release_refused_while_watchdog_park_still_torqued() {
    let mock = MockEndEffector::new(true);
    let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
    let t0 = Instant::now();
    let parking = view(false, true, false);
    rt.step_interlock(parking, t0).await;
    assert!(rt.observation().retention_active, "ParkRetention active");
    assert!(!rt.allow_lease_free_release(parking));
    // Leased normal operation also refused.
    assert!(!rt.allow_lease_free_release(view(true, true, false)));
    // E-Stop / Fault always allowed.
    let estop = ArmSafetyView {
        e_stop_latched: true,
        ..parking
    };
    assert!(rt.allow_lease_free_release(estop));
    // No lease and disarmed: allowed.
    assert!(rt.allow_lease_free_release(view(false, false, true)));
}

#[tokio::test]
async fn lease_free_release_allowed_during_disarmed_off_rest_retention() {
    let mock = MockEndEffector::new(true);
    let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
    let t0 = Instant::now();
    rt.step_interlock(view(true, true, false), t0).await;
    let disarmed = view(true, false, false);
    rt.step_interlock(disarmed, t0 + Duration::from_millis(50))
        .await;
    assert!(rt.allow_lease_free_release(disarmed));
}

#[tokio::test]
async fn safe_hold_enters_bounded_retention_and_allows_lease_free_release() {
    let mock = MockEndEffector::new(true);
    let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
    let t0 = Instant::now();
    let safe_hold = ArmSafetyView {
        in_safe_hold: true,
        is_torqued: true,
        ..Default::default()
    };

    // Entering SAFE-HOLD while holding a payload retains vacuum instead of dropping it,
    // while allowing operators to vent via the lease-free escape hatch.
    rt.step_interlock(safe_hold, t0).await;
    assert!(mock.keepalive());
    assert!(mock.calls().is_empty());
    assert!(rt.observation().retention_active);
    assert!(rt.allow_lease_free_release(safe_hold));

    // Retention expires cleanly with a vent pulse.
    rt.step_interlock(safe_hold, t0 + Duration::from_secs(30))
        .await;
    assert!(!mock.keepalive());
    assert_eq!(mock.calls(), vec!["release:All:Some(10)"]);
}

#[tokio::test]
async fn single_zone_escape_release_preserves_other_zone_keepalive_and_never_cuts_both_on_failure() {
    let mock = MockEndEffector::new(true);
    let rt = ToolIoRuntime::new(mock.clone(), test_cfg());
    let t0 = Instant::now();
    let estop = ArmSafetyView {
        e_stop_latched: true,
        is_torqued: true,
        ..Default::default()
    };

    // Enter E-Stop bounded retention while both zones (1 & 2) are holding.
    rt.step_interlock(estop, t0).await;
    assert!(rt.observation().retention_active);
    assert!(mock.keepalive());

    // 1. Failed single-zone vent of Zone 1 MUST NOT trigger a both-zone emergency_cut,
    //    and MUST keep keepalive + retention active for Zone 2.
    mock.fail_next_release.store(true, Ordering::Release);
    let err = rt.explicit_release(EndEffectorZone::Zone(1), Some(800)).await;
    assert!(err.is_err(), "failed single-zone release must return error");
    assert_eq!(
        mock.calls(),
        vec!["release:Zone(1):Some(800)"],
        "failed vent of Zone 1 must NOT trigger emergency_cut"
    );
    assert!(
        mock.keepalive(),
        "keepalive must stay enabled after failed Zone 1 vent"
    );
    assert!(
        rt.observation().retention_active,
        "retention must stay active after failed Zone 1 vent"
    );

    // 2. Successful single-zone vent of Zone 1 while Zone 2 still holds:
    //    Zone 2 MUST keep keepalive and remain in retention across subsequent safety polls.
    rt.explicit_release(EndEffectorZone::Zone(1), Some(800))
        .await
        .unwrap();
    assert!(
        mock.keepalive(),
        "Zone 2 must keep keepalive after Zone 1 explicit release"
    );
    assert!(
        rt.observation().retention_active,
        "retention must stay active for Zone 2"
    );

    rt.step_interlock(estop, t0 + Duration::from_secs(5)).await;
    assert!(mock.keepalive(), "Zone 2 keepalive must survive safety polls");
    assert!(rt.observation().retention_active);

    // 3. When retention expires at 30 s, only remaining Zone 2 is vented, then keepalive stops.
    rt.step_interlock(estop, t0 + Duration::from_secs(30))
        .await;
    assert!(
        !mock.keepalive(),
        "keepalive must stop once last holding zone expires"
    );
    assert!(!rt.observation().retention_active);
    assert_eq!(
        mock.calls(),
        vec![
            "release:Zone(1):Some(800)",
            "release:Zone(1):Some(800)",
            "release:Zone(2):Some(10)",
        ]
    );
}
