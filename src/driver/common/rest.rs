use std::time::{Duration, Instant};

use crate::driver::{
    joint_state_valid, CausalWindow, DriverCapabilities, RestPoseEnvelope, RestPoseGateStatus,
    RestPoseSample, StoppedDisableGate, WholeArmRestWindow,
};
use crate::model::JointState;

pub(in crate::driver) struct RestEvidence<'a> {
    pub states: &'a [JointState],
    pub caps: DriverCapabilities,
    pub pose_times: &'a [Option<Instant>],
    pub queue_bounds: &'a [Option<Instant>],
    pub now: Instant,
    pub age_limit: Duration,
    pub drain_incomplete: bool,
}

impl RestEvidence<'_> {
    pub(in crate::driver) fn sample(
        &self,
        env: RestPoseEnvelope,
        latest_rx: &[Option<Instant>],
    ) -> RestPoseSample {
        let mut states = [None; crate::rt_core::mailbox::MAX_DOF];
        for (slot, &axis) in states.iter_mut().zip(env.arm_joint_indices()) {
            // Offset-settling frames can replace the cached state without advancing its pose
            // timestamp. Do not attach that earlier pose witness to the newer state.
            if self.fresh_pose(axis) && self.pose_times.get(axis) == latest_rx.get(axis) {
                *slot = self.states.get(axis).copied();
            }
        }
        RestPoseSample {
            envelope: env,
            capabilities: self.caps,
            states,
        }
    }

    fn fresh_pose(&self, axis: usize) -> bool {
        [self.pose_times, self.queue_bounds]
            .into_iter()
            .all(|times| {
                times
                    .get(axis)
                    .copied()
                    .flatten()
                    .is_some_and(|at| self.now.saturating_duration_since(at) <= self.age_limit)
            })
    }
}

pub(in crate::driver) fn envelope(
    env: &RestPoseEnvelope,
    axis_count: usize,
    evidence: RestEvidence<'_>,
    window: &WholeArmRestWindow,
) -> RestPoseGateStatus {
    let RestEvidence {
        now,
        caps,
        drain_incomplete,
        ..
    } = evidence;
    if axis_count == 0 || env.check_capabilities(caps).is_err() {
        return RestPoseGateStatus::RefusedNonRest;
    }
    let arm_joints = env.arm_joint_indices();
    let mut missing_fresh = false;
    let mut total_dev = 0.0f32;
    for &i in arm_joints {
        if i >= axis_count {
            return RestPoseGateStatus::RefusedNonRest;
        }
        let Some(s) = evidence.states.get(i) else {
            return RestPoseGateStatus::RefusedNonRest;
        };
        let fresh_pose = evidence.fresh_pose(i);
        if fresh_pose {
            if !joint_state_valid(s, caps) {
                return RestPoseGateStatus::RefusedNonRest;
            }
            let Ok(dev) = env.check_joint(i, s, caps, None) else {
                return RestPoseGateStatus::RefusedNonRest;
            };
            total_dev += dev;
        } else {
            missing_fresh = true;
        }
    }
    if !missing_fresh && (!total_dev.is_finite() || total_dev > env.max_total_deviation) {
        return RestPoseGateStatus::RefusedNonRest;
    }
    if drain_incomplete {
        RestPoseGateStatus::PendingDrainOrWindow
    } else if missing_fresh {
        RestPoseGateStatus::StaleOrMissing
    } else if !window.is_confirmed(now, env.feedback_max_age) {
        RestPoseGateStatus::PendingDrainOrWindow
    } else {
        RestPoseGateStatus::Confirmed
    }
}

pub(in crate::driver) fn scalar(
    gate: Option<&StoppedDisableGate>,
    axis_count: usize,
    evidence: RestEvidence<'_>,
    windows: &[CausalWindow],
) -> RestPoseGateStatus {
    let RestEvidence {
        now,
        caps,
        drain_incomplete,
        ..
    } = evidence;
    let Some(gate) = gate else {
        return RestPoseGateStatus::RefusedNonRest;
    };
    if !gate.has_resting_pose {
        return RestPoseGateStatus::RefusedNonRest;
    }
    let arm_joints = gate.arm_joint_indices();
    if arm_joints.is_empty() || axis_count == 0 {
        return RestPoseGateStatus::RefusedNonRest;
    }
    let mut missing_fresh = false;
    let mut window_incomplete = false;
    for &i in arm_joints {
        if i >= axis_count {
            return RestPoseGateStatus::RefusedNonRest;
        }
        let Some(s) = evidence.states.get(i) else {
            return RestPoseGateStatus::RefusedNonRest;
        };
        let fresh_pose = evidence.fresh_pose(i);
        if fresh_pose {
            if !joint_state_valid(s, caps) || !gate.joint_at_rest(i, s.position) {
                return RestPoseGateStatus::RefusedNonRest;
            }
        } else {
            missing_fresh = true;
        }
        if !windows
            .get(i)
            .is_some_and(|w| w.is_confirmed(now, evidence.age_limit))
        {
            window_incomplete = true;
        }
    }
    if !drain_incomplete && missing_fresh {
        RestPoseGateStatus::StaleOrMissing
    } else if drain_incomplete || window_incomplete {
        RestPoseGateStatus::PendingDrainOrWindow
    } else {
        RestPoseGateStatus::Confirmed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motor_settings_sample_requires_matching_pose_and_queue_evidence() {
        let now = Instant::now();
        let old = now - Duration::from_millis(101);
        let env = RestPoseEnvelope::from_config(&crate::model::ArmConfig::rebot_dm());
        let mut states = [JointState::default(); 7];
        states[1].torque = 3.0;
        let mut poses = [Some(now); 7];
        poses[2] = Some(now - Duration::from_millis(1));
        let mut bounds = [Some(now); 7];
        bounds[3] = Some(old);
        let latest_rx = [Some(now); 7];
        let evidence = RestEvidence {
            states: &states,
            caps: DriverCapabilities::default(),
            pose_times: &poses,
            queue_bounds: &bounds,
            now,
            age_limit: env.feedback_max_age,
            drain_incomplete: false,
        };
        let sample = evidence.sample(env, &latest_rx);
        assert_eq!(sample.states[1].unwrap().torque, 3.0);
        assert!(sample.states[2].is_none());
        assert!(sample.states[3].is_none());
    }
}
