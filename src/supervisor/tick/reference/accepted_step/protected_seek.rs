//! Exercise the same two tick stages as the owner, with independently controlled
//! torque and action feedback ages and no driver writes.
use super::*;
use crate::driver::{ArmDriver, ArmDriverError, JointTarget, PosForceExt};
use crate::rt_core::broker::{ActionId, ClientId};
use crate::rt_core::session::{admit_internal, PreparedSession, SessionKind, SessionSlot};
use crate::supervisor_lock::DriverSlot;

struct Feedback {
    age: Duration,
    torque: bool,
    j7_stale: bool,
}

impl PosForceExt for Feedback {
    fn pos_force_feedback_fresh(&self) -> bool {
        !self.j7_stale
    }

    fn pos_force_last_fresh_position(&self) -> Option<f32> {
        Some(-0.25)
    }
}

impl ArmDriver for Feedback {
    fn capabilities(&self) -> crate::model::DriverCapabilities {
        crate::model::DriverCapabilities {
            torque_feedback: self.torque,
            ..Default::default()
        }
    }

    fn pos_force_ext(&self) -> Option<&dyn PosForceExt> {
        Some(self)
    }

    fn read_joint_states(&mut self) -> Result<Vec<crate::model::JointState>, ArmDriverError> {
        panic!("the guard must consume the tick sample")
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        panic!("no driver writes in the reference stage")
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        panic!("no torque transition in the reference stage")
    }

    fn is_feedback_valid(&self) -> bool {
        self.age < Duration::from_millis(250)
    }

    fn feedback_all_within(&self, _: usize, max_age: Duration) -> bool {
        self.age < max_age
    }
}

fn feedback(s: &mut SupervisorInner, ms: u64, torque: bool, j7_stale: bool) {
    let age = Duration::from_millis(ms);
    let drv = Box::new(Feedback {
        age,
        torque,
        j7_stale,
    });
    let mut slot = if s.rt_executor_owned {
        DriverSlot::exclusive(drv)
    } else {
        DriverSlot::legacy(drv)
    };
    slot.bind_current_thread();
    s.driver = Some(slot);
    s.driver_has_torque_feedback = torque;
    s.feedback_numeric_valid = true;
    s.last_can_feedback_instant = Instant::now().checked_sub(age);
}

fn start(s: &mut SupervisorInner, store: bool) -> u64 {
    let body = serde_json::json!({"store_offset":store});
    s.start_gripper_zero_check_with_auth_inner(&body, s.safety.epoch_id(), None)
        .unwrap()
        .0
}

fn armed() -> (SupervisorInner, usize) {
    let mut s = SupervisorInner::new(ArmConfig::rebot_dm());
    s.tick(0.02);
    let stamp = s.current_admission_stamp();
    SupervisorInner::enable_torque(s.check_admission(stamp).unwrap()).unwrap();
    let g = s.config.gripper_index().unwrap();
    s.measured_positions[g] = -0.2; // eligible for storage if mistaken for a stop
    s.commanded_positions[g] = -0.15;
    s.torques[g] = 0.0;
    s.scratch
        .before_velocities
        .clone_from(&s.commanded_velocities);
    (s, g)
}

fn fixture(rt: bool, store: bool) -> (SupervisorInner, usize, u64, tempfile::TempDir) {
    let (mut s, g) = armed();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("gripper_calib.json");
    std::fs::write(&path, b"{}").unwrap();
    s.gripper_calib_path = Some(path);
    s.defer_zero_check_persist = true;
    s.acquire_lease("seek-regression").unwrap();
    let id = start(&mut s, store);
    s.rt_executor_owned = rt;
    if rt {
        // Reproduce the executor installation order: an internal session reserves
        // the slot before the reference is installed. The worker owns the context.
        let traj = s.active_trajectory.take();
        let mut prepared = PreparedSession::exclusive(SessionKind::GripperZeroCheck, ClientId(0));
        prepared.action_id = Some(ActionId(id));
        let stamp = s.current_admission_stamp();
        let sid =
            admit_internal(s.check_admission(stamp).unwrap(), prepared, Instant::now()).unwrap();
        let params = s.zero_check_params.as_mut().unwrap();
        params.session_id = Some(sid);
        if store {
            assert!(params.persist_ctx.take().is_some());
            params.persist_ctx_id = 42;
        }
        s.active_trajectory = traj;
    }
    (s, g, id, dir)
}

fn release(
    s: &mut SupervisorInner,
    protected: Option<u64>,
    schedule: Option<ReleaseSchedule>,
) -> Option<DeferredActionDone> {
    let mut done = None;
    let fresh = s.hardware_feedback_fresh(Duration::from_millis(250));
    assert!(fresh);
    let (_, candidate) =
        s.tick_reference_for_release(schedule, 0.02, 0.02, fresh, protected, &mut done);
    assert!(candidate.is_none());
    done
}

fn assert_failed(s: &SupervisorInner, id: u64, code: &str) {
    assert!(s.active_trajectory.is_none());
    let a = s.last_action.as_ref().unwrap();
    assert_eq!(a.id, id);
    assert_eq!(a.state.as_str(), "failed");
    assert_eq!(a.code.as_ref().unwrap().as_str(), code);
    assert_eq!((a.stop_rad, a.offset_rad, a.pass), (None, None, None));
    assert!(!s.gripper_zero_checked);
    assert!(s.last_zero_check_offset.is_none());
    assert!(s.zero_check_params.is_none());
    assert!(s.zero_check_persisting.is_none());
    assert!(s.pending_zero_check_persist.is_none());
    assert!(s.is_torqued);
    assert!(!s.sessions.is_slot_occupied(SessionSlot::ExclusiveOutput));
    assert_eq!(
        s.sessions.stats().terminals_emitted,
        u64::from(s.rt_executor_owned)
    );
}

#[test]
fn stale_or_missing_torque_discards_store_on_both_owner_paths() {
    for rt in [false, true] {
        for (ms, torque) in [(60, true), (0, false)] {
            let (mut s, g, id, dir) = fixture(rt, true);
            let (tx, mut rx) = crate::rt_core::stream::channel(4);
            s.zero_check_stream_tx = Some(tx);
            let config = serde_json::to_value(&s.config).unwrap();
            let revision = s.gripper_calib_revision;
            let offset = s.gripper_calib_offset;
            feedback(&mut s, ms, torque, false);
            let protected = s.tick_gripper_stall(0.02);
            assert_eq!(protected, Some(id));
            assert!(s.gripper_stalled && s.gripper_force_capped);
            assert!(release(&mut s, protected, None).is_none());
            assert_failed(&s, id, "FEEDBACK_UNAVAILABLE");
            assert_eq!(s.commanded_positions[g], -0.2);
            assert_eq!(s.commanded_velocities[g], 0.0);
            assert_eq!(s.target_positions[g], -0.2);
            assert_eq!(serde_json::to_value(&s.config).unwrap(), config);
            assert_eq!(
                (s.gripper_calib_revision, s.gripper_calib_offset),
                (revision, offset)
            );
            if rt {
                assert!(matches!(
                    rx.try_pop().unwrap().payload,
                    ZeroCheckStreamEvent::Discard { persist_ctx_id: 42 }
                ));
            } else {
                assert!(s.pop_retired_zero_check_ctx().is_some());
            }
            assert!(rx.try_pop().is_none());
            assert_eq!(
                std::fs::read(dir.path().join("gripper_calib.json")).unwrap(),
                b"{}"
            );
            assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 1);
        }
    }
}

#[test]
fn feedback_hold_retires_before_skipped_slot_and_reanchors() {
    for missing in [true, false] {
        let (mut s, g, id, _dir) = fixture(true, false);
        let now = Instant::now();
        let slot = ReleaseSchedule {
            index: 1,
            scheduled_at: now,
            cutoff: now + Duration::from_millis(20),
        };
        s.begin_feetech_motion_release(Some(slot));
        s.gripper_stalled = true;
        s.gripper_force_capped = true;
        feedback(&mut s, 60, true, false);
        let protected = s.tick_gripper_stall(0.02);
        assert_eq!(protected, Some(id));
        assert!(release(&mut s, protected, (!missing).then_some(slot)).is_none());
        assert_failed(&s, id, "FEEDBACK_UNAVAILABLE");
        feedback(&mut s, 0, true, false);
        s.restore_feetech_anchor();
        assert_eq!(s.commanded_positions[g], -0.2);
        assert_eq!(s.target_positions[g], -0.2);
        assert_eq!(s.tick_gripper_stall(0.02), None);
        assert!(release(&mut s, None, None).is_none());
        assert_failed(&s, id, "FEEDBACK_UNAVAILABLE");
    }
}

#[test]
fn native_j7_failure_keeps_its_code_and_freeze_position() {
    let (mut s, g, id, _dir) = fixture(true, false);
    feedback(&mut s, 110, true, true);
    let protected = s.tick_gripper_stall(0.02);
    assert_eq!(protected, Some(id));
    assert!(release(&mut s, protected, None).is_none());
    assert_failed(&s, id, "J7_FEEDBACK_STALE");
    assert_eq!(s.commanded_positions[g], -0.25);
    assert_eq!(s.target_positions[g], -0.25);
}

#[test]
fn next_seek_ignores_old_id_and_accepts_fresh_torque_stop() {
    let (mut s, g, id, _dir) = fixture(false, false);
    feedback(&mut s, 60, true, false);
    let old = s.tick_gripper_stall(0.02);
    assert!(release(&mut s, old, None).is_none());
    assert_failed(&s, id, "FEEDBACK_UNAVAILABLE");
    s.driver = None;
    let next = start(&mut s, false);
    assert_ne!(next, id);
    feedback(&mut s, 0, true, false);
    assert_eq!(s.tick_gripper_stall(0.02), None);
    assert!(!s.gripper_stalled);
    assert!(release(&mut s, old, None).is_none());
    assert_eq!(s.active_trajectory.as_ref().unwrap().action_id, Some(next));
    s.torques[g] = 1.5;
    for _ in 0..GRIPPER_FORCE_CAP_TICKS {
        s.last_can_feedback_instant = Some(Instant::now());
        assert_eq!(s.tick_gripper_stall(0.02), None);
    }
    assert!(s.gripper_stalled && s.gripper_force_capped);
    assert!(release(&mut s, None, None).is_some());
    assert!(s.active_trajectory.is_none());
}

#[test]
fn ordinary_close_keeps_its_protective_hold_without_a_seek_failure() {
    let (mut s, g) = armed();
    let request = GripperRequest {
        command: GripperCommand::Close,
        fraction: None,
        grasp: false,
        speed: 0.3,
        timeout_s: None,
        tag: None,
    };
    let stamp = s.current_admission_stamp();
    let epoch = s.safety.epoch_id();
    SupervisorInner::start_gripper(s.check_admission(stamp).unwrap(), request, epoch).unwrap();
    feedback(&mut s, 60, true, false);
    assert_eq!(s.tick_gripper_stall(0.02), None);
    assert!(s.gripper_stalled && s.gripper_force_capped);
    assert_eq!(s.commanded_positions[g], -0.2);
    assert_eq!(s.commanded_velocities[g], 0.0);
}
