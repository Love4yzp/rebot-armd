use super::*;
use std::fmt::Write;
use armd::motion::{ActiveTrajectory, JointPath, PathTrajectory, Reference};
use armd::recording::RecordFrame;
use armd::replay::{plan_frames, ReplayInput, ReplayRequest};
use armd::trajectory::MultiJointQuinticTrajectory;

fn install_two_leg_path(h: &mut RtHarness) {
    let start = [0.0; 7];
    let mut via = start;
    via[0] = 0.02;
    let mut end = via;
    end[0] = 0.03;
    let first = PathTrajectory::new(JointPath {
        dof: 7,
        arm_dof: 6,
        q: vec![start, via],
        s: vec![0.0, 1.0],
        duration: 0.08,
        power_scale: 1.0,
    });
    let last = MultiJointQuinticTrajectory::new(&via, &start, &end, &start, 0.08).unwrap();
    h.inner.active_trajectory = Some(ActiveTrajectory::with_approach(None, Reference::Path(first), last));
    h.inner.safety.mark_motion_started().unwrap();
}

fn install_replay(h: &mut RtHarness) {
    let owner = &mut h.inner;
    let config = &owner.config;
    let start = owner.commanded_positions.clone();
    let mut end = start.clone();
    end[0] += 0.03;
    let frames = [
        RecordFrame { timestamp: 0.0, observation_state: start.clone(), action: start.clone() },
        RecordFrame { timestamp: 0.2, observation_state: end.clone(), action: end },
    ];
    let mut plan = plan_frames(
        ReplayInput {
            request: ReplayRequest {
                episode: "damiao-parity".into(),
                speed: 1.0,
                gripper: false,
                tag: None,
                allow_stale: false,
            },
            path: "damiao-parity.parquet".into(),
            profile_id: config.profile_id.clone(),
            dof: config.dof,
            arm_dof: config.arm_dof(),
            gripper_idx: config.gripper_index(),
            joint_names: config.joint_names.clone(),
            limits: config.limits.clone(),
            speed_limits: config.limits.clone(),
            ws: None,
            arm: config.arm_model.clone(),
            start,
            control_hz: config.control_frequency_hz,
            epoch: owner.safety.epoch_id(),
            workspace_revision: owner.workspace_revision,
            power: None,
            static_restricted: false,
            store: owner.episodes.clone(),
            zero_offsets: owner.joint_zero_offsets.clone(),
            tcp_offset: config.tcp_offset,
            active_tool: config.active_tool.clone(),
        },
        &frames,
    )
    .unwrap();
    plan.prepared_approach = None;
    let stamp = owner.current_admission_stamp();
    SupervisorInner::install_replay(owner.check_admission(stamp).unwrap(), plan).unwrap();
}

#[test]
fn golden_damiao_two_leg_path_and_replay_progress() {
    run_on_timed_thread(|| {
        // Captured with this fixture on 50163666, before A2b2.
        for (name, install, releases, expected) in [
            ("path", install_two_leg_path as fn(&mut RtHarness), 8, 0x3bcd_30d0_518e_447a),
            ("replay", install_replay, 23, 0x779b_0db2_c2b4_d2df),
        ] {
            let mut h = RtHarness::new([0.0; 7]);
            install(&mut h);
            let mut trace = String::new();
            for tick in 0..releases {
                let sample = h.measured_tick(Duration::from_millis(20));
                let (phase, elapsed) = match h.inner.active_trajectory.as_ref().map(|a| &a.reference) {
                    Some(Reference::Path(p)) => ("path", p.elapsed),
                    Some(Reference::Quintic(q)) => ("second-leg", q.elapsed),
                    Some(Reference::Replay(r)) => (r.phase_name(), r.t_s()),
                    None => ("done", 0.0),
                    _ => unreachable!(),
                };
                writeln!(
                    trace,
                    "{tick} {phase} {elapsed:.6} q={:?} dq={:?} {:?}",
                    h.inner.commanded_positions, h.inner.commanded_velocities, sample.tx,
                )
                .unwrap();
                if phase == "done" {
                    break;
                }
            }
            assert!(trace.lines().last().unwrap().contains(" done "), "{name} did not finish");
            let checksum = trace.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |hash, byte| {
                (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
            });
            assert_eq!(checksum, expected, "{name} trace changed from 50163666\n{trace}");
            println!("{name}\n{trace}");
        }
    });
}
