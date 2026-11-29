//! Owner-side stroke state for the executor calibration macro.

use crate::gripper_baseline::MoveRecord;
use crate::supervisor::SupervisorInner;

/// One completed calibration stroke, sampled on the tick that ended the move.
#[derive(Debug, Clone)]
pub struct CalibrationStroke {
    pub child_seq: u32,
    pub record: MoveRecord,
    pub planned_speed_rad_s: f64,
    pub end_measured_rad: f32,
}

impl PartialEq for CalibrationStroke {
    fn eq(&self, other: &Self) -> bool {
        self.child_seq == other.child_seq
            && self.planned_speed_rad_s == other.planned_speed_rad_s
            && self.end_measured_rad == other.end_measured_rad
            && self.record.direction == other.record.direction
            && self.record.start_rad == other.record.start_rad
            && self.record.end_rad == other.record.end_rad
            && self.record.calibration == other.record.calibration
            && self.record.samples.iter().eq(other.record.samples.iter())
    }
}

/// At most one stroke can await pickup before the next child is installed.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct CalibrationRun {
    pub(crate) stroke: Option<CalibrationStroke>,
    taken: u32,
    candidate: Option<Box<CalibrationCandidate>>,
    pub(crate) finish: Option<(crate::rt_core::requests::actions::ActionStamp, bool)>,
}

impl SupervisorInner {
    pub(crate) fn record_executor_calibration_stroke(
        &mut self,
        action: Option<u64>,
        record: MoveRecord,
        planned_speed_rad_s: f64,
        end_measured_rad: f32,
    ) {
        if let Some(run) = self.macro_run.as_mut().filter(|run| Some(run.id) == action) {
            if let Some(calibration) = run.calibration.as_mut().filter(|cal| cal.stroke.is_none()) {
                calibration.stroke = Some(CalibrationStroke {
                    child_seq: run.child.seq,
                    record,
                    planned_speed_rad_s,
                    end_measured_rad,
                });
                return;
            }
        }
        self.recycle_move_samples_rt(record.samples);
    }
}

/// Payload prepared by the worker. After installation it carries the displaced data
/// into the macro retirement queue.
#[derive(Debug, Clone)]
pub struct CalibrationCandidate {
    pub(crate) baseline: Option<crate::gripper_baseline::FreeTorqueBaseline>,
    pub(crate) expected_generation: u64,
    pub(crate) pending: Vec<MoveRecord>,
}

impl PartialEq for CalibrationCandidate {
    fn eq(&self, other: &Self) -> bool {
        self.baseline == other.baseline && self.expected_generation == other.expected_generation
    }
}

impl SupervisorInner {
    pub(crate) fn take_executor_calibration_stroke(
        &mut self,
        action: u64,
        child_seq: u32,
    ) -> Option<CalibrationStroke> {
        let run = self.macro_run.as_mut().filter(|run| {
            run.id == action && !run.finishing && !run.stop_requested
                && run.child.seq == child_seq && matches!(run.sub, crate::macro_action::SubState::Done(_))
        })?;
        let calibration = run.calibration.as_mut()?;
        if !calibration.stroke.as_ref().is_some_and(|stroke| stroke.child_seq == child_seq) {
            return None;
        }
        calibration.taken += 1;
        calibration.stroke.take()
    }

    pub(crate) fn stage_executor_calibration(
        &mut self,
        action: u64,
        candidate: Box<CalibrationCandidate>,
    ) -> Option<Box<CalibrationCandidate>> {
        let calibration = self.macro_run.as_mut().filter(|run| {
            run.id == action && !run.finishing && !run.stop_requested
        }).and_then(|run| run.calibration.as_mut());
        match calibration {
            Some(cal) if cal.candidate.is_none()
                && cal.taken == super::CALIBRATION_STROKE_COUNT
                && cal.stroke.is_none()
                && self.gripper_baseline_generation == candidate.expected_generation =>
            {
                cal.candidate = Some(candidate);
                None
            }
            _ => Some(candidate),
        }
    }

    pub(crate) fn validate_executor_calibration_finish(
        &self,
        run: &crate::macro_action::MacroRun,
    ) -> Result<(), &'static str> {
        let Some(cal) = run.calibration.as_ref() else { return Ok(()); };
        let candidate = cal.candidate.as_ref().ok_or("CALIBRATION_INCOMPLETE")?;
        if cal.taken != super::CALIBRATION_STROKE_COUNT
            || run.children != cal.taken
            || cal.stroke.is_some()
            || !matches!(run.sub, crate::macro_action::SubState::Done(_))
        {
            return Err("CALIBRATION_INCOMPLETE");
        }
        if self.gripper_baseline_generation != candidate.expected_generation {
            return Err("CALIBRATION_CHANGED");
        }
        Ok(())
    }

    pub(crate) fn commit_executor_calibration(&mut self, action: u64) -> Result<(), &'static str> {
        let Some(run) = self.macro_run.as_ref().filter(|run| run.id == action) else {
            return Ok(());
        };
        let Some(cal) = run.calibration.as_ref() else { return Ok(()); };
        let (stamp, check_workspace) = cal.finish.ok_or("CALIBRATION_INCOMPLETE")?;
        crate::rt_core::requests::actions::recheck_calibration_finish(self, &stamp, check_workspace)?;
        self.validate_executor_calibration_finish(run)?;
        let candidate = self.macro_run.as_mut().unwrap().calibration.as_mut().unwrap().candidate.as_mut().unwrap();
        std::mem::swap(&mut self.gripper_baseline, &mut candidate.baseline);
        std::mem::swap(&mut self.gripper_baseline_pending, &mut candidate.pending);
        self.gripper_baseline_generation += 1;
        self.gripper_baseline_dirty = true;
        self.gripper_last_contact = None;
        Ok(())
    }
}
