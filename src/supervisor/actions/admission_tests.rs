//! Characterize the internal gates in isolation. Callers can impose further
//! checks (e.g. zero-check commit tests torque and park before the static gate).
use super::super::driver_transitions::{DisableOrigin, TorqueTransition};
use super::super::*;
use crate::collision::CollisionHold;
use crate::driver::DisableKind;
use crate::rt_core::config_iface::ConfigDomain;

fn armed() -> SupervisorInner {
    let mut s = SupervisorInner::new(ArmConfig::rebot_dm());
    s.tick(0.02);
    let stamp = s.current_admission_stamp();
    SupervisorInner::enable_torque(s.check_admission(stamp).unwrap()).unwrap();
    gates(&s, Ok(()), Ok(()), Ok(()));
    s
}

type Gate = Result<(), &'static str>;

fn gates(s: &SupervisorInner, ordinary: Gate, rt: Gate, prepared: Gate) {
    let epoch = s.safety.epoch_id();
    let heartbeat = s.last_heartbeat;
    let action = s.last_action.as_ref().map(|a| (a.id, a.state));
    let target = s.target_positions.clone();
    let hold = s.collision.hold;
    let latched = s.e_stop_latched.load(Ordering::SeqCst);

    assert_eq!(
        s.action_preconditions()
            .map_err(crate::rt_core::ops::static_code),
        ordinary
    );
    assert_eq!(s.action_preconditions_static(), rt);
    assert_eq!(s.check_prepared_fresh_static(epoch), prepared);

    assert_eq!(s.safety.epoch_id(), epoch);
    assert_eq!(s.last_heartbeat, heartbeat);
    assert_eq!(s.last_action.as_ref().map(|a| (a.id, a.state)), action);
    assert_eq!(s.target_positions, target);
    assert_eq!(s.collision.hold, hold);
    assert_eq!(s.e_stop_latched.load(Ordering::SeqCst), latched);
}

fn busy(s: &SupervisorInner, reason: &str, rt_busy: bool) {
    assert_eq!(s.busy_reason_static(), Some(reason));
    assert_eq!(s.has_busy_reason(), rt_busy);
    assert!(matches!(s.action_preconditions(),
        Err(ArmError::Motion(MotionError::MotionBusy(msg))) if msg == reason));
    gates(
        s,
        Err("MOTION_BUSY"),
        if rt_busy { Err("MOTION_BUSY") } else { Ok(()) },
        if reason == "macro finishing hold pending bus acceptance" {
            Err("MOTION_BUSY")
        } else {
            Err("PLAN_STALE")
        },
    );
}

#[test]
fn finishing_alone_differs_but_does_not_mask_calibration_in_static_gate() {
    let mut s = armed();
    let id = s.begin_action("sequence", None);
    s.macro_run = Some(MacroRun::new(
        id,
        s.safety.epoch_id(),
        s.current_admission_stamp(),
    ));
    gates(&s, Ok(()), Ok(()), Ok(()));
    s.macro_run.as_mut().unwrap().finishing = true;
    let finishing = "macro finishing hold pending bus acceptance";
    busy(&s, finishing, false);
    assert_eq!(s.replay_preconditions_static(), Ok(()));
    s.calibration_busy = true;
    busy(&s, finishing, true);
    assert_eq!(s.replay_preconditions_static(), Err("MOTION_BUSY"));
    assert!(s.macro_run.as_ref().unwrap().finishing);
    s.pending_normal_unload = true;
    workspace(
        &s,
        Some("a macro action is running"),
        Some("a macro action is running"),
    );
    s.macro_run = None;
    workspace(&s, Some("a park is running"), Some("a park is running"));
}

#[test]
fn transition_checks_are_specific_to_the_ordinary_gate() {
    let mut s = armed();
    let check = |s: &SupervisorInner| {
        gates(s, Err("MOTION_BUSY"), Ok(()), Ok(()));
        assert!(matches!(s.action_preconditions(),
            Err(ArmError::Motion(MotionError::MotionBusy(msg)))
                if msg == "a torque transition or park is pending"));
    };
    s.disable_pending = true;
    check(&s);
    s.disable_pending = false;
    s.torque_transition = Some(TorqueTransition::Disable {
        origin: DisableOrigin::Detached { deadline: None },
        kind: DisableKind::DisableRequested {
            started_at: Instant::now(),
        },
    });
    check(&s);
    s.torque_transition = None;
    s.park_continuation = Some(ParkContinuation {
        action_id: s.begin_action("park", None),
        phase: ParkContinuationPhase::ReadyForPlan,
        broker: None,
        epoch: s.safety.epoch_id(),
        stop_gen: 0,
        lease_gen: None,
        workspace_revision: s.workspace_revision,
        motion_config_revision: s.motion_config_revision,
        deadline: Instant::now() + Duration::from_secs(1),
    });
    check(&s);
}

#[test]
fn earlier_refusals_win_even_when_later_gates_would_disagree() {
    let mut s = armed();
    s.calibration_busy = true;
    assert!(s
        .core
        .config_mut()
        .begin_reconcile(ConfigDomain::Workspace, s.workspace_revision));
    gates(
        &s,
        Err("CONFIG_BUSY"),
        Err("CONFIG_BUSY"),
        Err("CONFIG_BUSY"),
    );
    s.collision.hold = Some(CollisionHold {
        joint: 0,
        residual_nm: 2.0,
        threshold_nm: 1.0,
        since_s: 1.0,
        quiet_s: 0.0,
    });
    gates(
        &s,
        Err("COLLISION_HOLD"),
        Err("COLLISION_HOLD"),
        Err("COLLISION_HOLD"),
    );
    s.disable_pending = true;
    gates(
        &s,
        Err("MOTION_BUSY"),
        Err("COLLISION_HOLD"),
        Err("COLLISION_HOLD"),
    );
    s.pending_normal_unload = true;
    gates(&s, Err("NOT_ARMED"), Err("NOT_ARMED"), Err("NOT_ARMED"));
    s.pending_normal_unload = false;
    s.pending_rearm = true;
    gates(&s, Err("NOT_ARMED"), Err("NOT_ARMED"), Err("NOT_ARMED"));
    s.e_stop_latched.store(true, Ordering::SeqCst);
    gates(
        &s,
        Err("ESTOP_ACTIVE"),
        Err("ESTOP_ACTIVE"),
        Err("ESTOP_ACTIVE"),
    );
    s.handover_settling_since = Some(Instant::now());
    gates(
        &s,
        Err("HANDOVER_SETTLING"),
        Err("REJECTED"),
        Err("REJECTED"),
    );
    assert_eq!(
        s.check_prepared_fresh_static(s.safety.epoch_id().wrapping_add(1)),
        Err("PLAN_STALE")
    );
}

#[test]
fn busy_reasons_keep_their_order_and_each_blocks_static_admission() {
    let mut s = armed();
    s.commanded_velocities[0] = 0.01;
    s.set_servo_target(&s.commanded_positions.clone(), 0);
    busy(&s, "servo streaming is active", true);
    s.commanded_velocities[0] = 0.0;
    busy(&s, "servo streaming is active", true);
    s.test_start_zero_heap_jog_rt(0.01, 1.0);
    busy(&s, "a trajectory is running", true);
    s.release_servo_target();
    busy(&s, "a trajectory is running", true);
    #[cfg(feature = "policy-runtime")]
    {
        s.policy_run = s.policy_run_spare.take();
        busy(&s, "a policy run is active", true);
        s.active_trajectory = None;
        busy(&s, "a policy run is active", true);
        s.policy_loading = true;
        busy(&s, "a policy is loading", true);
        s.policy_run = None;
        busy(&s, "a policy is loading", true);
    }
    s.zero_check_persisting = Some(42);
    busy(&s, "gripper calibration is being persisted", true);
    s.active_trajectory = None;
    #[cfg(feature = "policy-runtime")]
    {
        s.policy_loading = false;
    }
    busy(&s, "gripper calibration is being persisted", true);
    s.calibration_busy = true;
    busy(&s, "a calibration apply is running", true);
    s.zero_check_persisting = None;
    busy(&s, "a calibration apply is running", true);
}

fn workspace(s: &SupervisorInner, normal: Option<&str>, calibration: Option<&str>) {
    assert_eq!(s.workspace_change_blocker_static(), normal);
    assert_eq!(
        s.workspace_change_blocker_for_calibration_static(),
        calibration
    );
}

#[test]
fn workspace_calibration_skips_only_its_own_busy_flag() {
    let mut s = armed();
    s.calibration_busy = true;
    let busy = Some("a calibration apply is running");
    workspace(&s, busy, None);
    s.commanded_velocities[0] = 0.01;
    workspace(&s, busy, Some("the arm is still moving"));
    #[cfg(feature = "policy-runtime")]
    {
        s.policy_loading = true;
        workspace(&s, busy, Some("a policy is loading"));
    }
    s.zero_check_persisting = Some(42);
    workspace(&s, busy, Some("gripper calibration is being persisted"));
}

#[test]
fn velocity_threshold_is_inclusive_on_both_sides() {
    let mut s = armed();
    let limit = 1e-3_f32;
    for sign in [-1.0, 1.0] {
        *s.commanded_velocities.last_mut().unwrap() = sign * f32::from_bits(limit.to_bits() - 1);
        assert_eq!(s.busy_reason_static(), None);
        assert!(!s.has_busy_reason());
        workspace(&s, None, None);
        gates(&s, Ok(()), Ok(()), Ok(()));
        *s.commanded_velocities.last_mut().unwrap() = sign * limit;
        busy(&s, "the arm is still moving", true);
        let moving = Some("the arm is still moving");
        workspace(&s, moving, moving);
    }
}
