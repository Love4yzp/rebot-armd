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
